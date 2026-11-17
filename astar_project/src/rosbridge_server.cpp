#include "autorob/gateway.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <functional>
#include <condition_variable>
#include <deque>
#include <exception>
#include <iostream>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace autorob {
namespace {

constexpr int kPort = 9095;
constexpr std::size_t kMaximumLineBytes = 64 * 1024 * 1024;
constexpr auto kServiceTimeout = std::chrono::seconds(3);

const std::string* string_field(const JsonValue::Object& object, const std::string& name) {
    const JsonValue* value = json_field(object, name);
    return value == nullptr ? nullptr : value->string();
}

bool bool_field(const JsonValue::Object& object, const std::string& name, bool& output) {
    const JsonValue* value = json_field(object, name);
    if (value == nullptr || value->boolean() == nullptr) return false;
    output = *value->boolean();
    return true;
}

JsonValue::Object protocol_object(const std::string& operation) {
    return JsonValue::Object{{"op", JsonValue(operation)}};
}

}  // namespace

// 每个连接有读、写两个线程；消息先入有界队列，写线程独占套接字发送顺序。
// 慢客户端触发队列上限或发送超时会被关闭，避免拖住其他客户端。
struct Gateway::Connection {
    Connection(ConnectionId input_id, int input_fd) : id(input_id), fd(input_fd) {}
    ~Connection() { ::close(fd); }

    // No network wait in a hub callback. One writer owns the byte stream.
    bool send_json(const JsonValue& message) {
        std::string line = stringify_json(message) + "\n";
        std::lock_guard<std::mutex> lock(mutex);
        if (closed || draining) return false;
        if (line.size() > kMaximumLineBytes || queued_bytes > kMaximumLineBytes - line.size() ||
            outgoing.size() >= 1024) {
            close_locked();
            return false;
        }
        queued_bytes += line.size();
        outgoing.push_back(std::move(line));
        ready.notify_one();
        return true;
    }

    void write_loop() {
        while (true) {
            std::string line;
            {
                std::unique_lock<std::mutex> lock(mutex);
                ready.wait(lock, [&] { return closed || draining || !outgoing.empty(); });
                if (closed || outgoing.empty()) break;
                line = std::move(outgoing.front());
                outgoing.pop_front();
            }
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            std::size_t sent = 0;
            while (sent < line.size() && !closed) {
                const auto n = send(fd, line.data() + sent, line.size() - sent, MSG_DONTWAIT);
                if (n > 0) sent += static_cast<std::size_t>(n);
                else if (n < 0 && errno == EINTR) continue;
                else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    pollfd descriptor{fd, POLLOUT, 0};
                    const auto result = poll(&descriptor, 1, 50);
                    if (result < 0 && errno != EINTR) { close(); break; }
                } else { close(); break; }
                if (std::chrono::steady_clock::now() >= deadline) { close(); break; }
            }
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (closed) break;
                queued_bytes -= line.size();
            }
        }
        close();
    }

    int socket_fd() const { return closed ? -1 : fd; }
    void finish_writes() {
        std::lock_guard<std::mutex> lock(mutex);
        draining = true;
        ready.notify_one();
    }
    void close() {
        std::lock_guard<std::mutex> lock(mutex);
        close_locked();
    }
    void interrupt() { close(); }
    void join() {
        if (reader.joinable()) reader.join();
        if (writer.joinable()) writer.join();
    }

    const ConnectionId id;
    std::atomic_bool cleaned{false}, reader_done{false}, writer_done{false};
    std::thread reader, writer;

private:
    void close_locked() {
        if (!closed.exchange(true)) shutdown(fd, SHUT_RDWR);
        outgoing.clear();
        queued_bytes = 0;
        ready.notify_all();
    }
    // Never recycle fd until both threads have joined and all callbacks release
    // their shared references; shutdown interrupts I/O without releasing fd.
    const int fd;
    std::atomic_bool closed{false};
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<std::string> outgoing;
    std::size_t queued_bytes{0};
    bool draining{false};
};

// 外部服务调用的关联状态：提供者、调用者、服务名、响应回调和超时时刻。
struct Gateway::PendingCall {
    ConnectionId provider_owner;
    ConnectionId caller_owner;
    std::string service;
    ServiceResponder respond;
    std::chrono::steady_clock::time_point deadline;
};

Gateway::Gateway(Hub& hub) : hub_(hub) {}

Gateway::~Gateway() {
    stopping_ = true;
    shutdown_clients();
    close_listener();
}

bool Gateway::start(std::string& error) {
    stopping_ = false;
    listener_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (listener_fd_ < 0) {
        error = std::strerror(errno);
        return false;
    }

    int reuse_address = 1;
    if (setsockopt(listener_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address)) != 0) {
        error = std::strerror(errno);
        close_listener();
        return false;
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(kPort);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(listener_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        error = std::strerror(errno);
        close_listener();
        return false;
    }
    if (listen(listener_fd_, 16) != 0) {
        error = std::strerror(errno);
        close_listener();
        return false;
    }
    return true;
}

int Gateway::run_until_stopped(volatile std::sig_atomic_t& stop_requested, std::string& error) {
    while (stop_requested == 0 && !stopping_) {
        pollfd descriptor{listener_fd_, POLLIN, 0};
        const int result = poll(&descriptor, 1, 100);
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            error = std::strerror(errno);
            return 1;
        }
        expire_pending_calls();
        reap_clients();
        if (result > 0 && (descriptor.revents & POLLIN) != 0) {
            const int client_fd = accept(listener_fd_, nullptr, nullptr);
            if (client_fd >= 0) {
                auto connection = std::make_shared<Connection>(next_connection_id_++, client_fd);
                {
                    std::lock_guard<std::mutex> lock(clients_mutex_);
                    clients_.push_back(connection);
                }
                try {
                    connection->writer = std::thread([connection] {
                        try { connection->write_loop(); }
                        catch (const std::exception&) { connection->close(); }
                        connection->writer_done = true;
                    });
                    connection->reader = std::thread([this, connection] {
                        try { connection_loop(connection); }
                        catch (const std::exception&) { connection->close(); cleanup_connection(connection); }
                        connection->reader_done = true;
                    });
                } catch (const std::exception& exception) {
                    connection->close();
                    error = exception.what();
                    return 1;
                }
            } else if (errno != EINTR) {
                error = std::strerror(errno);
                return 1;
            }
        }
    }
    stopping_ = true;
    shutdown_clients();
    return 0;
}

// TCP 是字节流：按换行拆分 JSON，跨 recv 保存半条消息，一次 recv 也可包含多条。
void Gateway::connection_loop(const std::shared_ptr<Connection>& connection) {
    std::string buffered;
    char chunk[16384];
    while (!stopping_ && connection->socket_fd() >= 0) {
        const int fd = connection->socket_fd();
        if (fd < 0) break;
        const ssize_t received = recv(fd, chunk, sizeof(chunk), 0);
        if (received < 0 && errno == EINTR) continue;
        if (received <= 0) break;
        // Scan only newly received bytes, not the entire accumulated partial line.
        std::size_t begin = 0;
        for (std::size_t i = 0; i < static_cast<std::size_t>(received); ++i) {
            if (chunk[i] != '\n') continue;
            buffered.append(chunk + begin, i - begin);
            begin = i + 1;
            if (buffered.size() > kMaximumLineBytes) { connection->close(); break; }
            JsonValue message;
            std::string parse_error;
            if (!parse_json(buffered, message, parse_error) || !message.is_object()) {
                send_status(connection, "error", "malformed JSON request");
            } else if (!stopping_ && connection->socket_fd() >= 0) {
                handle_message(connection, message);
            }
            buffered.clear();
        }
        buffered.append(chunk + begin, static_cast<std::size_t>(received) - begin);
        if (buffered.size() > kMaximumLineBytes) { connection->close(); break; }
    }
    cleanup_connection(connection);
}

void Gateway::cleanup_connection(const std::shared_ptr<Connection>& connection) {
    bool expected = false;
    if (!connection->cleaned.compare_exchange_strong(expected, true)) return;
    hub_.remove_owner(connection->id);
    fail_pending_for_provider(connection->id, "service provider disconnected");
    discard_pending_for_caller(connection->id);
    connection->finish_writes();
}

// 根据 op 分派主题操作、服务注册/调用和服务响应；网络协议细节留在网关层。
void Gateway::handle_message(const std::shared_ptr<Connection>& connection, const JsonValue& message) {
    const JsonValue::Object& object = *message.object();
    const JsonValue* request_id = json_field(object, "id");
    const std::string* operation = string_field(object, "op");
    if (operation == nullptr) {
        send_status(connection, "error", "request requires string op", request_id);
        return;
    }

    auto require_topic = [&]() -> const std::string* {
        const std::string* topic = string_field(object, "topic");
        if (topic == nullptr) send_status(connection, "error", "request requires string topic", request_id);
        return topic;
    };
    if (*operation == "advertise") {
        const std::string* topic = require_topic();
        if (topic == nullptr || string_field(object, "type") == nullptr) {
            if (topic != nullptr) send_status(connection, "error", "advertise requires string type", request_id);
            return;
        }
        hub_.advertise(connection->id, *topic);
    } else if (*operation == "unadvertise") {
        if (const std::string* topic = require_topic()) hub_.unadvertise(connection->id, *topic);
    } else if (*operation == "publish") {
        const std::string* topic = require_topic();
        const JsonValue* payload = json_field(object, "msg");
        if (topic == nullptr || payload == nullptr) {
            if (topic != nullptr) send_status(connection, "error", "publish requires msg", request_id);
            return;
        }
        if (!hub_.publish(connection->id, *topic, *payload)) {
            send_status(connection, "error", "publish requires advertisement on this connection", request_id);
        }
    } else if (*operation == "subscribe") {
        const std::string* topic = require_topic();
        if (topic == nullptr || string_field(object, "type") == nullptr) {
            if (topic != nullptr) send_status(connection, "error", "subscribe requires string type", request_id);
            return;
        }
        std::weak_ptr<Connection> subscriber = connection;
        hub_.subscribe(connection->id, *topic, [subscriber](const std::string& published_topic, const JsonValue& payload) {
            if (const auto target = subscriber.lock()) {
                JsonValue::Object publication = protocol_object("publish");
                publication["topic"] = JsonValue(published_topic);
                publication["msg"] = payload;
                target->send_json(JsonValue(std::move(publication)));
            }
        });
        send_status(connection, "info", "subscribed to " + *topic, request_id);
    } else if (*operation == "unsubscribe") {
        if (const std::string* topic = require_topic()) hub_.unsubscribe(connection->id, *topic);
    } else if (*operation == "advertise_service") {
        const std::string* service = string_field(object, "service");
        if (service == nullptr || string_field(object, "type") == nullptr) {
            send_status(connection, "error", "advertise_service requires string service and type", request_id);
            return;
        }
        std::weak_ptr<Connection> provider = connection;
        hub_.advertise_service(connection->id, *service,
                               [this, provider](ServiceRequest request) {
                                   if (!forward_to_provider(provider, std::move(request))) {
                                       // forward_to_provider completes the caller response on failure.
                                   }
                               });
        send_status(connection, "info", "advertised service " + *service, request_id);
    } else if (*operation == "unadvertise_service") {
        const std::string* service = string_field(object, "service");
        if (service == nullptr) {
            send_status(connection, "error", "unadvertise_service requires string service", request_id);
            return;
        }
        hub_.unadvertise_service(connection->id, *service);
    } else if (*operation == "call_service") {
        const std::string* service = string_field(object, "service");
        const JsonValue* arguments = json_field(object, "args");
        if (service == nullptr || request_id == nullptr || arguments == nullptr) {
            send_status(connection, "error", "call_service requires service, id, and args", request_id);
            return;
        }
        const JsonValue caller_id = *request_id;
        const std::string service_name = *service;
        const bool dispatched = hub_.call_service(
            service_name, *arguments, connection->id,
            [this, caller = std::weak_ptr<Connection>(connection), service_name, caller_id](ServiceReply reply) {
                if (const auto target = caller.lock()) send_service_response(target, service_name, caller_id, reply);
            });
        if (!dispatched) {
            send_service_response(connection, service_name, caller_id,
                                  ServiceReply{JsonValue::Object{}, false, "service unavailable"});
        }
    } else if (*operation == "service_response") {
        finish_provider_response(connection, object);
    } else {
        send_status(connection, "error", "unknown operation", request_id);
    }
}

bool Gateway::forward_to_provider(const std::weak_ptr<Connection>& weak_provider, ServiceRequest request) {
    const auto provider = weak_provider.lock();
    if (!provider || provider->cleaned) {
        request.respond(ServiceReply{JsonValue::Object{}, false, "service provider unavailable"});
        return false;
    }
    // 转发时生成内部唯一 ID，避免不同调用者使用相同原始 ID 导致响应串线。
    const std::string provider_id = "provider-call-" + std::to_string(next_provider_call_id_++);
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_calls_.emplace(provider_id, PendingCall{provider->id, request.caller_owner, request.service,
                                                         request.respond,
                                                         std::chrono::steady_clock::now() + kServiceTimeout});
    }
    JsonValue::Object forwarded = protocol_object("call_service");
    forwarded["service"] = JsonValue(request.service);
    forwarded["id"] = JsonValue(provider_id);
    forwarded["args"] = std::move(request.args);
    if (provider->send_json(JsonValue(std::move(forwarded)))) return true;

    PendingCall pending;
    bool found = false;
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        const auto iterator = pending_calls_.find(provider_id);
        if (iterator != pending_calls_.end()) {
            pending = std::move(iterator->second);
            pending_calls_.erase(iterator);
            found = true;
        }
    }
    if (found) pending.respond(ServiceReply{JsonValue::Object{}, false, "service provider unavailable"});
    return false;
}

// 响应必须同时匹配内部 ID、提供者连接和服务名；取出后删除，防止重复完成。
void Gateway::finish_provider_response(const std::shared_ptr<Connection>& provider,
                                       const JsonValue::Object& response) {
    const std::string* service = string_field(response, "service");
    const JsonValue* id_value = json_field(response, "id");
    const JsonValue* values = json_field(response, "values");
    bool result = false;
    if (service == nullptr || id_value == nullptr || values == nullptr || !bool_field(response, "result", result) ||
        id_value->string() == nullptr) {
        send_status(provider, "error", "invalid service_response");
        return;
    }
    const std::string* status = string_field(response, "status");
    if (json_field(response, "status") != nullptr && status == nullptr) {
        send_status(provider, "error", "service_response status must be string");
        return;
    }
    PendingCall pending;
    bool found = false;
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        const auto iterator = pending_calls_.find(*id_value->string());
        if (iterator != pending_calls_.end() && iterator->second.provider_owner == provider->id &&
            iterator->second.service == *service) {
            pending = std::move(iterator->second);
            pending_calls_.erase(iterator);
            found = true;
        }
    }
    if (!found) {
        send_status(provider, "error", "unknown or stale service response id");
        return;
    }
    pending.respond(ServiceReply{*values, result, status == nullptr ? "" : *status});
}

// 主循环回收过期调用；先移出待处理表，再在锁外执行响应回调。
void Gateway::expire_pending_calls() {
    std::vector<PendingCall> expired;
    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        for (auto iterator = pending_calls_.begin(); iterator != pending_calls_.end();) {
            if (iterator->second.deadline <= now) {
                expired.push_back(std::move(iterator->second));
                iterator = pending_calls_.erase(iterator);
            } else {
                ++iterator;
            }
        }
    }
    for (auto& pending : expired) pending.respond(ServiceReply{JsonValue::Object{}, false, "service call timed out"});
}

void Gateway::fail_pending_for_provider(ConnectionId provider_owner, const std::string& reason) {
    std::vector<PendingCall> failed;
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        for (auto iterator = pending_calls_.begin(); iterator != pending_calls_.end();) {
            if (iterator->second.provider_owner == provider_owner) {
                failed.push_back(std::move(iterator->second));
                iterator = pending_calls_.erase(iterator);
            } else {
                ++iterator;
            }
        }
    }
    for (auto& pending : failed) pending.respond(ServiceReply{JsonValue::Object{}, false, reason});
}

void Gateway::discard_pending_for_caller(ConnectionId caller_owner) {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    for (auto iterator = pending_calls_.begin(); iterator != pending_calls_.end();) {
        iterator = iterator->second.caller_owner == caller_owner ? pending_calls_.erase(iterator) : std::next(iterator);
    }
}

void Gateway::reap_clients() {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    for (auto it = clients_.begin(); it != clients_.end();) {
        if ((*it)->reader_done && (*it)->writer_done) {
            (*it)->join();
            it = clients_.erase(it);
        } else ++it;
    }
}

void Gateway::shutdown_clients() {
    hub_.request_stop();
    std::vector<std::shared_ptr<Connection>> clients;
    {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        clients = clients_;
    }
    // Interrupt I/O first; descriptor destruction follows both thread joins.
    for (const auto& connection : clients) connection->interrupt();
    for (const auto& connection : clients) connection->join();
    for (const auto& connection : clients) cleanup_connection(connection);
}

void Gateway::send_status(const std::shared_ptr<Connection>& connection, const std::string& level,
                          const std::string& message, const JsonValue* request_id) const {
    JsonValue::Object status = protocol_object("status");
    status["level"] = JsonValue(level);
    status["msg"] = JsonValue(message);
    if (request_id != nullptr) status["id"] = *request_id;
    connection->send_json(JsonValue(std::move(status)));
}

void Gateway::send_service_response(const std::shared_ptr<Connection>& connection,
                                    const std::string& service, const JsonValue& id,
                                    const ServiceReply& reply) const {
    JsonValue::Object response = protocol_object("service_response");
    response["service"] = JsonValue(service);
    response["id"] = id;
    response["values"] = reply.values;
    response["result"] = JsonValue(reply.result);
    response["status"] = JsonValue(reply.status);
    connection->send_json(JsonValue(std::move(response)));
}

void Gateway::close_listener() {
    if (listener_fd_ >= 0) {
        close(listener_fd_);
        listener_fd_ = -1;
    }
}

}  // namespace autorob
