#include "middleware.hpp"
#include <stdexcept>
#include <utility>

namespace pendularm {
// 传输无关的消息路由：Topic 排队分发，Service 用内部唯一 ID 关联调用与响应。
namespace {
const Json& required(const Json& m,const std::string& key) {
    auto v=m.find(key); if (!v) throw std::runtime_error("missing field: "+key); return *v;
}
std::string text(const Json& m,const std::string& key) {
    const auto& v=required(m,key); if (!v.is_string()) throw std::runtime_error(key+" must be a string"); return v.string();
}
std::string name(const Json& m,const std::string& key) {
    auto n=text(m,key); if (n.empty() || n[0]!='/') throw std::runtime_error(key+" must start with /"); return n;
}
}
Router::Endpoint Router::connect(Sink sink) {
    return connect(DeliverySink([sink=std::move(sink)](const Json& message,Delivery delivery) {
        sink(message);
        if (delivery) delivery(true);
    }));
}
Router::Endpoint Router::connect(DeliverySink sink) {
    auto id=next_endpoint_++; peers_.emplace(id,Peer{std::move(sink),{}, {}}); return id;
}
void Router::send(Endpoint endpoint,const Json& message,Delivery delivery) {
    auto i=peers_.find(endpoint);
    // 回调可能断开自身连接，先复制 sink，避免使用已被删除的 map 元素。
    if (i!=peers_.end()) { auto sink=i->second.sink; sink(message,std::move(delivery)); }
    else if (delivery) delivery(false);
}
void Router::status(Endpoint endpoint,const Json& request,const std::string& level,const std::string& message) {
    Json::Object response{{"op","status"},{"level",level},{"msg",message}};
    if (auto id=request.find("id")) response["id"]=*id;
    send(endpoint,Json(std::move(response)));
}
void Router::fail(const Pending& call,const std::string& reason) {
    send(call.caller,Json::Object{{"op","service_response"},{"service",call.service},
        {"id",call.id},{"values",Json::Object{}},{"result",false},{"status",reason}});
}
void Router::disconnect(Endpoint endpoint) {
    // 同时清理订阅、服务归属及在途调用；提供者掉线须通知尚在线的调用者。
    peers_.erase(endpoint);
    for (auto i=services_.begin();i!=services_.end();) {
        if (i->second==endpoint) i=services_.erase(i); else ++i;
    }
    std::vector<Pending> failed;
    for (auto i=pending_.begin();i!=pending_.end();) {
        if (i->second.caller==endpoint || i->second.provider==endpoint) {
            if (i->second.caller!=endpoint) failed.push_back(i->second);
            i=pending_.erase(i);
        } else ++i;
    }
    for (const auto& call:failed) fail(call,"service provider disconnected");
}
void Router::expire(Clock::time_point now) {
    std::vector<Pending> expired;
    for (auto i=pending_.begin();i!=pending_.end();) {
        if (!i->second.responding && i->second.deadline<=now) {
            expired.push_back(i->second); i=pending_.erase(i);
        } else ++i;
    }
    for (const auto& call:expired) fail(call,"service call timed out");
}
bool Router::continue_call(Endpoint provider,const std::string& id) {
    auto i=pending_.find(id);
    if (i==pending_.end() || i->second.provider!=provider || i->second.responding) return false;
    i->second.deadline=Clock::now()+timeout_;
    return true;
}
bool Router::has_pending_calls(Endpoint caller) const {
    for (const auto& entry:pending_) if (entry.second.caller==caller) return true;
    return false;
}
void Router::drain(std::size_t budget) {
    while (budget-- && !events_.empty()) {
        Event event=std::move(events_.front()); events_.pop_front();
        Json message=Json::Object{{"op","publish"},{"topic",event.topic},{"msg",std::move(event.payload)}};
        for (auto recipient:event.recipients) {
            auto peer=peers_.find(recipient);
            if (peer!=peers_.end() && peer->second.subscriptions.count(event.topic)) send(recipient,message);
        }
    }
}
void Router::receive(Endpoint endpoint,const Json& m) {
    if (!peers_.count(endpoint)) return;
    try {
        if (!m.is_object()) throw std::runtime_error("protocol message must be an object");
        auto op=text(m,"op");
        if (op=="advertise" || op=="unadvertise" || op=="subscribe" || op=="unsubscribe" || op=="publish") {
            auto topic=name(m,"topic");
            if (op=="advertise" || op=="subscribe") (void)text(m,"type");
            if (op=="advertise") peers_.at(endpoint).publishers.insert(topic);
            else if (op=="unadvertise") peers_.at(endpoint).publishers.erase(topic);
            else if (op=="subscribe") {
                peers_.at(endpoint).subscriptions.insert(topic);
                status(endpoint,m,"info","subscribed to "+topic);
            } else if (op=="unsubscribe") peers_.at(endpoint).subscriptions.erase(topic);
            else {
                const auto& payload=required(m,"msg");
                if (events_.size()>=4096) throw std::runtime_error("topic queue full");
                Event event{topic,payload,{}};
                // 捕获发布时已存在的订阅者；后来订阅的端点不会得到旧消息。
                for (const auto& peer:peers_) if (peer.second.subscriptions.count(topic)) event.recipients.push_back(peer.first);
                if (!event.recipients.empty()) events_.push_back(std::move(event));
            }
        } else if (op=="advertise_service") {
            auto service=name(m,"service"); (void)text(m,"type");
            services_[service]=endpoint;
            status(endpoint,m,"info","advertised service "+service);
        } else if (op=="unadvertise_service") {
            auto service=name(m,"service"); auto i=services_.find(service);
            if (i!=services_.end() && i->second==endpoint) services_.erase(i);
        } else if (op=="call_service") {
            auto service=name(m,"service"); const auto& id=required(m,"id"); const auto& args=required(m,"args");
            Pending call{endpoint,0,id,service,Clock::now()+timeout_,false};
            auto provider=services_.find(service);
            if (provider==services_.end()) { fail(call,"no provider for "+service); return; }
            if (pending_.size()>=4096) { fail(call,"too many outstanding service calls"); return; }
            call.provider=provider->second;
            auto key="provider_call_"+std::to_string(next_call_++);
            // 外部 ID 可重复且可为任意 JSON；内部生成唯一 ID 避免串包，响应再还原。
            pending_.emplace(key,call);
            send(call.provider,Json::Object{{"op","call_service"},{"service",service},{"id",key},{"args",args}});
        } else if (op=="service_response") {
            auto service=name(m,"service"); const auto& id=required(m,"id");
            (void)required(m,"values"); (void)required(m,"result");
            auto i=id.is_string()?pending_.find(id.string()):pending_.end();
            if (i==pending_.end() || i->second.provider!=endpoint || i->second.service!=service)
                // ID、服务名和提供者身份都必须匹配，拒绝伪造或迟到的响应。
                throw std::runtime_error("unknown service response ID or provider");
            if (i->second.responding)
                throw std::runtime_error("service response is already awaiting delivery");
            const std::string key=id.string();
            Pending call=i->second;
            i->second.responding=true;
            // 发起发送不等于送达；直到投递回调才结束 pending 的生命周期。
            Json response=m; response.object()["id"]=call.id;
            if (!response.find("status")) response.object()["status"]="";
            send(call.caller,response,[this,key](bool delivered) {
                auto pending=pending_.find(key);
                if (pending==pending_.end()) return;
                Pending completed=pending->second;
                pending_.erase(pending);
                if (!delivered) {
                    Json request=Json::Object{{"id",key}};
                    status(completed.provider,request,"error",
                           "service caller disconnected before response delivery");
                }
            });
        } else throw std::runtime_error("unknown operation: "+op);
    } catch (const std::exception& e) { status(endpoint,m,"error",e.what()); }
}
} // namespace pendularm
