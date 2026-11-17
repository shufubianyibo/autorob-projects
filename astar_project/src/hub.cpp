#include "autorob/hub.hpp"

#include <vector>

namespace autorob {

void Hub::advertise(ConnectionId owner, const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex_);
    publishers_[topic].insert(owner);
}

void Hub::unadvertise(ConnectionId owner, const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = publishers_.find(topic);
    if (found == publishers_.end()) {
        return;
    }
    found->second.erase(owner);
    if (found->second.empty()) {
        publishers_.erase(found);
    }
}

void Hub::subscribe(ConnectionId owner, const std::string& topic, TopicCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    subscribers_[topic][owner] = std::move(callback);
}

void Hub::unsubscribe(ConnectionId owner, const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = subscribers_.find(topic);
    if (found == subscribers_.end()) {
        return;
    }
    found->second.erase(owner);
    if (found->second.empty()) {
        subscribers_.erase(found);
    }
}

// 主题是一对多分发：锁内复制回调，锁外调用，避免回调重入 Hub 时死锁。
bool Hub::publish(ConnectionId owner, const std::string& topic, const JsonValue& message) const {
    std::vector<TopicCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        // Authorization and subscriber snapshot share one synchronization point.
        // A registration on another connection or topic grants no permission.
        const auto publisher = publishers_.find(topic);
        if (publisher == publishers_.end() || publisher->second.count(owner) == 0) return false;
        const auto found = subscribers_.find(topic);
        if (found == subscribers_.end()) {
            return true;
        }
        callbacks.reserve(found->second.size());
        for (const auto& [owner, callback] : found->second) {
            (void)owner;
            callbacks.push_back(callback);
        }
    }
    for (const auto& callback : callbacks) {
        callback(topic, message);
    }
    return true;
}

// 同名服务只有一个当前处理器；新注册会覆盖旧注册（包括内置服务）。
void Hub::advertise_service(ConnectionId owner, const std::string& service, ServiceHandler handler) {
    std::lock_guard<std::mutex> lock(mutex_);
    services_[service] = ServiceRegistration{owner, std::move(handler)};
}

void Hub::unadvertise_service(ConnectionId owner, const std::string& service) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto found = services_.find(service);
    if (found != services_.end() && found->second.owner == owner) {
        services_.erase(found);
    }
}

// 返回 true 只表示找到并调用处理器；业务成功与否由 ServiceReply.result 表示。
// 处理器在调用线程执行，Hub 自身并没有工作线程池。
bool Hub::call_service(const std::string& service, JsonValue args, ConnectionId caller_owner,
                       ServiceResponder responder) const {
    ServiceHandler handler;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto found = services_.find(service);
        if (found == services_.end()) {
            return false;
        }
        handler = found->second.handler;
    }
    handler(ServiceRequest{service, std::move(args), caller_owner, std::move(responder)});
    return true;
}

// 连接断开时按 owner 清理该连接的发布、订阅和服务注册。
void Hub::remove_owner(ConnectionId owner) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto iterator = publishers_.begin(); iterator != publishers_.end();) {
        iterator->second.erase(owner);
        iterator = iterator->second.empty() ? publishers_.erase(iterator) : std::next(iterator);
    }
    for (auto iterator = subscribers_.begin(); iterator != subscribers_.end();) {
        iterator->second.erase(owner);
        iterator = iterator->second.empty() ? subscribers_.erase(iterator) : std::next(iterator);
    }
    for (auto iterator = services_.begin(); iterator != services_.end();) {
        iterator = iterator->second.owner == owner ? services_.erase(iterator) : std::next(iterator);
    }
}

}  // namespace autorob
