#pragma once

#include "autorob/json.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace autorob {

using ConnectionId = std::uint64_t;
using TopicCallback = std::function<void(const std::string&, const JsonValue&)>;

struct ServiceReply {
    JsonValue values{JsonValue::Object{}};
    bool result{false};
    std::string status;
};

using ServiceResponder = std::function<void(ServiceReply)>;

struct ServiceRequest {
    std::string service;
    JsonValue args;
    ConnectionId caller_owner{0};
    ServiceResponder respond;
};

using ServiceHandler = std::function<void(ServiceRequest)>;

// 进程内消息中心：主题支持多个订阅者，服务名映射一个处理器；owner=0 用于内置组件。
class Hub {
public:
    Hub() = default;
    ~Hub() = default;

    Hub(const Hub&) = delete;
    Hub& operator=(const Hub&) = delete;

    void request_stop() { stopping_ = true; }
    bool stopping() const { return stopping_; }

    void advertise(ConnectionId owner, const std::string& topic);
    void unadvertise(ConnectionId owner, const std::string& topic);
    void subscribe(ConnectionId owner, const std::string& topic, TopicCallback callback);
    void unsubscribe(ConnectionId owner, const std::string& topic);
    bool publish(ConnectionId owner, const std::string& topic, const JsonValue& message) const;

    void advertise_service(ConnectionId owner, const std::string& service, ServiceHandler handler);
    void unadvertise_service(ConnectionId owner, const std::string& service);
    bool call_service(const std::string& service, JsonValue args, ConnectionId caller_owner,
                      ServiceResponder responder) const;
    void remove_owner(ConnectionId owner);

private:
    struct ServiceRegistration {
        ConnectionId owner;
        ServiceHandler handler;
    };

    std::atomic_bool stopping_{false};
    mutable std::mutex mutex_;
    std::unordered_map<std::string, std::unordered_set<ConnectionId>> publishers_;
    std::unordered_map<std::string, std::unordered_map<ConnectionId, TopicCallback>> subscribers_;
    std::unordered_map<std::string, ServiceRegistration> services_;
};

}  // namespace autorob
