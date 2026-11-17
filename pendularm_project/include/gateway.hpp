#pragma once
#include "middleware.hpp"
#include <chrono>
#include <csignal>
#include <deque>
#include <map>

namespace pendularm {
class Gateway {
    // 管理 TCP 客户端及逐连接缓冲；按换行帧把 JSON 交给 Router。
public:
    explicit Gateway(Router& router);
    ~Gateway();
    Gateway(const Gateway&)=delete;
    Gateway& operator=(const Gateway&)=delete;
    // work 每次执行一批有界计算；返回是否仍有工作，以决定下一轮是否等待。
    void run(const volatile std::sig_atomic_t& stop,const std::function<bool()>& work={});
private:
    struct Client {
        struct Output {
            std::string line;
            Router::Delivery delivery;
        };
        struct DeferredDelivery {
            Router::Delivery delivery;
            std::chrono::steady_clock::time_point ready;
        };
        Router::Endpoint endpoint=0;
        std::string input;
        std::size_t consumed=0;
        std::deque<Output> output;
        std::deque<DeferredDelivery> deferred;
        std::size_t offset=0, queued_bytes=0;
        // offset 是当前输出帧已发送字节数；queued_bytes 为所有未发送字节数。
        bool read_eof=false;
        bool closing=false;
    };
    Router& router_;
    int listener_=-1;
    std::map<int,Client> clients_;
    void accept_clients();
    void enqueue(int fd,const Json& message,Router::Delivery delivery={});
    void read_client(int fd);
    void process_lines(int fd);
    void write_client(int fd);
    void finish_deliveries();
    void close_clients();
};
} // namespace pendularm
