// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "middleware.hpp"
#include <stdexcept>
#include <utility>

namespace pendularm {
namespace {
const Json& required(const Json& m,const std::string& key) {
    auto v=m.find(key); if (!v) throw std::runtime_error("missing field: "+key); return *v;
}
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_malformed_input_isolation_and_topic_delivery
// TEST-MAP: 仅本地完整套件：非法协议隔离与主题转发；不是提交的五组测试。
std::string text(const Json& m,const std::string& key) {
    const auto& v=required(m,key); if (!v.is_string()) throw std::runtime_error(key+" must be a string"); return v.string();
}
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_malformed_input_isolation_and_topic_delivery
// TEST-MAP: 仅本地完整套件：非法协议隔离与主题转发；不是提交的五组测试。
std::string name(const Json& m,const std::string& key) {
    auto n=text(m,key); if (n.empty() || n[0]!='/') throw std::runtime_error(key+" must start with /"); return n;
}
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
Router::Endpoint Router::connect(Sink sink) {
    return connect(DeliverySink([sink=std::move(sink)](const Json& message,Delivery delivery) {
        sink(message);
        if (delivery) delivery(true);
    }));
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
Router::Endpoint Router::connect(DeliverySink sink) {
    auto id=next_endpoint_++; peers_.emplace(id,Peer{std::move(sink),{}, {}}); return id;
}
// TEST-MAP: tests/test_parameters.py -> test_support/external.py::Parameters.test_values_roundtrip_and_versions_are_per_parameter
// TEST-MAP: 保存任意 JSON 值；版本按参数独立递增。
void Router::send(Endpoint endpoint,const Json& message,Delivery delivery) {
    auto i=peers_.find(endpoint);
    // A local callback may disconnect itself, so do not execute through the map.
    if (i!=peers_.end()) { auto sink=i->second.sink; sink(message,std::move(delivery)); }
    else if (delivery) delivery(false);
}
// TEST-MAP: tests/test_fk.py -> test_support/test_phase3.py::Phase3Tests.test_camera_complete_periodic_and_late_subscription
// TEST-MAP: 零配置保留 origin，fixed 与可动关节均完整发布。
void Router::status(Endpoint endpoint,const Json& request,const std::string& level,const std::string& message) {
    Json::Object response{{"op","status"},{"level",level},{"msg",message}};
    if (auto id=request.find("id")) response["id"]=*id;
    send(endpoint,Json(std::move(response)));
}
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_external_service_correlation_and_disconnect
// TEST-MAP: 仅本地完整套件：外部服务关联与断连；不是提交的五组测试。
void Router::fail(const Pending& call,const std::string& reason) {
    send(call.caller,Json::Object{{"op","service_response"},{"service",call.service},
        {"id",call.id},{"values",Json::Object{}},{"result",false},{"status",reason}});
}
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_external_service_correlation_and_disconnect
// TEST-MAP: 仅本地完整套件：外部服务关联与断连；不是提交的五组测试。
void Router::disconnect(Endpoint endpoint) {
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
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
void Router::expire(Clock::time_point now) {
    std::vector<Pending> expired;
    for (auto i=pending_.begin();i!=pending_.end();) {
        if (!i->second.responding && i->second.deadline<=now) {
            expired.push_back(i->second); i=pending_.erase(i);
        } else ++i;
    }
    for (const auto& call:expired) fail(call,"service call timed out");
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
bool Router::continue_call(Endpoint provider,const std::string& id) {
    auto i=pending_.find(id);
    if (i==pending_.end() || i->second.provider!=provider || i->second.responding) return false;
    i->second.deadline=Clock::now()+timeout_;
    return true;
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
bool Router::has_pending_calls(Endpoint caller) const {
    for (const auto& entry:pending_) if (entry.second.caller==caller) return true;
    return false;
}
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_periodic_current_complete_topics_without_new_inputs
// TEST-MAP: 无新输入仍周期发布；晚订阅第一帧完整且及时。
void Router::drain(std::size_t budget) {
    // 中文导读：topic 用队列投递，避免 publish 回调继续 publish 造成无限同步递归。
    while (budget-- && !events_.empty()) {
        Event event=std::move(events_.front()); events_.pop_front();
        Json message=Json::Object{{"op","publish"},{"topic",event.topic},{"msg",std::move(event.payload)}};
        for (auto recipient:event.recipients) {
            auto peer=peers_.find(recipient);
            if (peer!=peers_.end() && peer->second.subscriptions.count(event.topic)) send(recipient,message);
        }
    }
}
// TEST-MAP: tests/test_parameters.py -> test_support/external.py::Parameters.test_values_roundtrip_and_versions_are_per_parameter
// TEST-MAP: 保存任意 JSON 值；版本按参数独立递增。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_periodic_current_complete_topics_without_new_inputs
// TEST-MAP: 无新输入仍周期发布；晚订阅第一帧完整且及时。
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_external_service_correlation_and_disconnect
// TEST-MAP: 仅本地完整套件：外部服务关联与断连；不是提交的五组测试。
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
            // 外部客户端可重复使用同一 ID；发给 provider 时改成内部唯一 ID 以隔离并发调用。
            pending_.emplace(key,call);
            send(call.provider,Json::Object{{"op","call_service"},{"service",service},{"id",key},{"args",args}});
        } else if (op=="service_response") {
            auto service=name(m,"service"); const auto& id=required(m,"id");
            (void)required(m,"values"); (void)required(m,"result");
            auto i=id.is_string()?pending_.find(id.string()):pending_.end();
            if (i==pending_.end() || i->second.provider!=endpoint || i->second.service!=service)
                throw std::runtime_error("unknown service response ID or provider");
            if (i->second.responding)
                throw std::runtime_error("service response is already awaiting delivery");
            const std::string key=id.string();
            Pending call=i->second;
            i->second.responding=true;
            Json response=m; response.object()["id"]=call.id;
            // 回到 caller 前还原原始 JSON ID，不能把内部 ID 泄露成应答 ID。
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
