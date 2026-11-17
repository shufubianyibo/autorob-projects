#pragma once

#include <csignal>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "autorob/hub.hpp"

namespace autorob {

// 将换行分隔的 TCP/JSON 请求转换成 Hub 调用，并管理连接和外部服务生命周期。
class Gateway {
public:
    explicit Gateway(Hub& hub);
    ~Gateway();

    Gateway(const Gateway&) = delete;
    Gateway& operator=(const Gateway&) = delete;

    bool start(std::string& error);
    int run_until_stopped(volatile std::sig_atomic_t& stop_requested, std::string& error);

private:
    struct Connection;
    struct PendingCall;

    void connection_loop(const std::shared_ptr<Connection>& connection);
    void cleanup_connection(const std::shared_ptr<Connection>& connection);
    void handle_message(const std::shared_ptr<Connection>& connection, const JsonValue& message);
    bool forward_to_provider(const std::weak_ptr<Connection>& provider, ServiceRequest request);
    void finish_provider_response(const std::shared_ptr<Connection>& provider,
                                  const JsonValue::Object& response);
    void expire_pending_calls();
    void fail_pending_for_provider(ConnectionId provider_owner, const std::string& reason);
    void discard_pending_for_caller(ConnectionId caller_owner);
    void shutdown_clients();
    void reap_clients();
    void send_status(const std::shared_ptr<Connection>& connection, const std::string& level,
                     const std::string& message, const JsonValue* request_id = nullptr) const;
    void send_service_response(const std::shared_ptr<Connection>& connection,
                               const std::string& service, const JsonValue& id,
                               const ServiceReply& reply) const;
    void close_listener();

    Hub& hub_;
    int listener_fd_{-1};
    std::atomic_bool stopping_{false};
    std::atomic<ConnectionId> next_connection_id_{1};
    std::atomic<std::uint64_t> next_provider_call_id_{1};
    std::mutex clients_mutex_;
    std::vector<std::shared_ptr<Connection>> clients_;
    std::mutex pending_mutex_;
    std::unordered_map<std::string, PendingCall> pending_calls_;
};

}  // namespace autorob
