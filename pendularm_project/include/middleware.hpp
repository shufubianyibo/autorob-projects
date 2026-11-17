#pragma once
#include "json.hpp"
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>

namespace pendularm {
// Router 与传输无关；内部节点用回调连接，和 TCP 端点使用同一消息信封。
// Topic 排队投递，Service 通过在途调用表关联请求和响应。
class Router {
public:
    using Endpoint = std::uint64_t;
    using Clock = std::chrono::steady_clock;
    using Sink = std::function<void(const Json&)>;
    using Delivery = std::function<void(bool)>;
    using DeliverySink = std::function<void(const Json&,Delivery)>;
    explicit Router(std::chrono::milliseconds timeout=std::chrono::seconds(5)) : timeout_(timeout) {}
    Endpoint connect(Sink sink);
    Endpoint connect(DeliverySink sink);
    void disconnect(Endpoint endpoint);
    void receive(Endpoint endpoint, const Json& message);
    void drain(std::size_t budget=128);
    void expire(Clock::time_point now=Clock::now());
    // 本地协作式任务只对仍有调用者的请求续期；外部服务使用普通固定超时。
    bool continue_call(Endpoint provider,const std::string& id);
    bool has_pending_calls(Endpoint caller) const;
    bool queued() const { return !events_.empty(); }
private:
    struct Peer { DeliverySink sink; std::set<std::string> subscriptions, publishers; };
    struct Pending {
        Endpoint caller, provider;
        Json id;
        std::string service;
        Clock::time_point deadline;
        bool responding=false;
    };
    struct Event { std::string topic; Json payload; std::vector<Endpoint> recipients; };
    std::map<Endpoint,Peer> peers_;
    std::map<std::string,Endpoint> services_;
    std::map<std::string,Pending> pending_;
    std::deque<Event> events_;
    Endpoint next_endpoint_=1;
    std::uint64_t next_call_=1;
    std::chrono::milliseconds timeout_;
    void send(Endpoint endpoint,const Json& message,Delivery delivery={});
    void status(Endpoint endpoint,const Json& request,const std::string& level,const std::string& text);
    void fail(const Pending& call,const std::string& reason);
};
} // namespace pendularm
