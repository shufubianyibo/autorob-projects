#pragma once
#include "json.hpp"
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>

namespace pendularm {
// 中文导读：Router 统一处理进程内节点和 TCP 客户端的主题/服务协议，自己不计算 FK。
// The router is transport-independent. Internal nodes connect a callback and
// use the same envelopes as TCP endpoints; nested topic delivery is queued.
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
    // Cooperative local providers renew only calls that still have a caller.
    // External providers retain the ordinary fixed timeout.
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
