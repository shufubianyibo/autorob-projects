// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "gateway.hpp"
#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>

namespace pendularm {
namespace {
constexpr std::size_t max_frame=4*1024*1024;
// 中文导读：max_frame 是完整消息上限；io_budget 只是一次循环的工作额度，不是消息上限。
constexpr std::size_t max_output=8*1024*1024;
constexpr std::size_t io_budget=64*1024;
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
void configure(int fd) {
    int flags=fcntl(fd,F_GETFL,0);
    if (flags<0 || fcntl(fd,F_SETFL,flags|O_NONBLOCK)<0 || fcntl(fd,F_SETFD,FD_CLOEXEC)<0)
        throw std::runtime_error(std::string("configure socket: ")+std::strerror(errno));
#ifdef SO_NOSIGPIPE
    int one=1;
    if (setsockopt(fd,SOL_SOCKET,SO_NOSIGPIPE,&one,sizeof(one))<0)
        throw std::runtime_error("configure SO_NOSIGPIPE failed");
#endif
}
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
Gateway::Gateway(Router& router) : router_(router) {
    listener_=socket(AF_INET,SOCK_STREAM,0);
    if (listener_<0) throw std::runtime_error(std::string("socket: ")+std::strerror(errno));
    try {
        configure(listener_);
        int one=1;
        if (setsockopt(listener_,SOL_SOCKET,SO_REUSEADDR,&one,sizeof(one))<0) throw std::runtime_error("SO_REUSEADDR failed");
        sockaddr_in address{}; address.sin_family=AF_INET; address.sin_port=htons(9095);
        address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        if (bind(listener_,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0)
            throw std::runtime_error(std::string("bind 127.0.0.1:9095: ")+std::strerror(errno));
        if (listen(listener_,128)<0) throw std::runtime_error(std::string("listen: ")+std::strerror(errno));
    } catch (...) { close(listener_); listener_=-1; throw; }
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
Gateway::~Gateway() {
    // Disconnect may notify other clients; preserve the client map until done.
    for (auto& entry:clients_) entry.second.closing=true;
    close_clients();
    if (listener_>=0) close(listener_);
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
void Gateway::accept_clients() {
    for (int count=0;count<32;++count) {
        int fd=accept(listener_,nullptr,nullptr);
        if (fd<0) {
            if (errno==EINTR) continue;
            if (errno==EAGAIN || errno==EWOULDBLOCK) return;
            // Resource exhaustion must not kill established connections.
            return;
        }
        if (clients_.size()>=256) { close(fd); continue; }
        try { configure(fd); } catch (...) { close(fd); continue; }
        auto& client=clients_[fd];
        client.endpoint=router_.connect(Router::DeliverySink(
            [this,fd](const Json& m,Router::Delivery delivery) {
                enqueue(fd,m,std::move(delivery));
            }));
    }
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
void Gateway::enqueue(int fd,const Json& message,Router::Delivery delivery) {
    auto i=clients_.find(fd);
    if (i==clients_.end() || i->second.closing) {
        if (delivery) delivery(false);
        return;
    }
    auto& c=i->second;
    auto line=message.dump(); line+='\n';
    if (line.size()>max_output-c.queued_bytes) {
        c.closing=true;
        if (delivery) delivery(false);
        return;
    }
    c.queued_bytes+=line.size();
    c.output.push_back(Client::Output{std::move(line),std::move(delivery)});
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
void Gateway::read_client(int fd) {
    // TCP 是字节流：一次 recv 可能只有半条消息，也可能带多条；先追加到持久 input。
    // EAGAIN 表示当前没数据，不能当成连接错误；EINTR 则重试。
    auto& c=clients_.at(fd); char buffer[16384];
    for (std::size_t count=0;count<io_budget && !c.closing && !c.read_eof;) {
        auto n=recv(fd,buffer,sizeof(buffer),0);
        if (n>0) {
            count+=static_cast<std::size_t>(n); c.input.append(buffer,static_cast<std::size_t>(n));
            if (c.input.size()-c.consumed>max_frame+io_budget) c.closing=true;
        } else if (n==0) { c.read_eof=true; return; }
        else if (errno==EINTR) continue;
        else { if (errno!=EAGAIN && errno!=EWOULDBLOCK) c.closing=true; return; }
    }
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
// TEST-MAP: 本地套件 -> test_support/test_phase1.py::Phase1Tests.test_malformed_input_isolation_and_topic_delivery
// TEST-MAP: 仅本地完整套件：非法协议隔离与主题转发；不是提交的五组测试。
void Gateway::process_lines(int fd) {
    // 换行才结束一条 JSON。未到换行必须保留缓冲，不能提前解析或丢弃尾部半条消息。
    auto& c=clients_.at(fd);
    for (int count=0;count<64 && !c.closing;++count) {
        auto end=c.input.find('\n',c.consumed);
        if (end==std::string::npos) { if (c.input.size()-c.consumed>max_frame) c.closing=true; break; }
        auto length=end-c.consumed;
        if (length>max_frame) { c.closing=true; break; }
        auto line=c.input.substr(c.consumed,length); c.consumed=end+1;
        if (line.find_first_not_of(" \t\r")==std::string::npos) continue;
        try { router_.receive(c.endpoint,Json::parse(line)); }
        catch (const std::exception& e) { enqueue(fd,Json::Object{{"op","status"},{"level","error"},{"msg",e.what()}}); }
        // Deliver each publication before processing subsequent unsubscribe or
        // subscribe frames; this preserves arrival order without replay.
        router_.drain();
    }
    if (c.consumed) { c.input.erase(0,c.consumed); c.consumed=0; }
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
void Gateway::write_client(int fd) {
    // 非阻塞 send 可能只发出部分字节；offset 记录进度，下轮从剩余部分接着发。
    auto& c=clients_.at(fd);
    std::size_t remaining=io_budget;
    while (!c.output.empty() && remaining && !c.closing) {
        auto& output=c.output.front();
        auto& line=output.line;
        auto size=std::min(remaining,line.size()-c.offset);
#ifdef MSG_NOSIGNAL
        constexpr int flags=MSG_NOSIGNAL;
#else
        constexpr int flags=0;
#endif
        auto n=send(fd,line.data()+c.offset,size,flags);
        if (n>0) {
            auto sent=static_cast<std::size_t>(n);
            remaining-=sent; c.offset+=sent; c.queued_bytes-=sent;
            if (c.offset==line.size()) {
                auto delivery=std::move(output.delivery);
                c.output.pop_front(); c.offset=0;
                if (delivery) {
                    if (c.read_eof) c.deferred.push_back(Client::DeferredDelivery{
                        std::move(delivery),std::chrono::steady_clock::now()+
                            std::chrono::milliseconds(20)});
                    else delivery(true);
                }
            }
        } else if (n<0 && errno==EINTR) continue;
        else { if (n==0 || (errno!=EAGAIN && errno!=EWOULDBLOCK)) c.closing=true; return; }
    }
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
void Gateway::finish_deliveries() {
    const auto now=std::chrono::steady_clock::now();
    for (auto& entry:clients_) {
        auto& client=entry.second;
        if (client.deferred.empty() || client.closing) continue;
        int error=0;
        socklen_t length=sizeof(error);
        if (getsockopt(entry.first,SOL_SOCKET,SO_ERROR,&error,&length)<0 || error!=0) {
            client.closing=true;
            continue;
        }
        while (!client.deferred.empty() && client.deferred.front().ready<=now) {
            auto delivery=std::move(client.deferred.front().delivery);
            client.deferred.pop_front();
            if (delivery) delivery(true);
        }
    }
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
void Gateway::close_clients() {
    for (auto i=clients_.begin();i!=clients_.end();) {
        if (!i->second.closing) { ++i; continue; }
        for (auto& output:i->second.output)
            if (output.delivery) output.delivery(false);
        for (auto& deferred:i->second.deferred)
            if (deferred.delivery) deferred.delivery(false);
        auto endpoint=i->second.endpoint; close(i->first); i=clients_.erase(i);
        router_.disconnect(endpoint);
    }
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_fragmented_near_mib_fetch_and_roundtrip
// TEST-MAP: 近 1 MiB 分片收发不截断；半条消息不阻塞其他连接。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_periodic_current_complete_topics_without_new_inputs
// TEST-MAP: 无新输入仍周期发布；晚订阅第一帧完整且及时。
void Gateway::run(const volatile std::sig_atomic_t& stop,const std::function<bool()>& work) {
    // poll 配合每轮工作预算，保证大消息/慢连接不饿死其他连接和 FK 周期任务。
    bool working=false;
    while (!stop) {
        bool buffered=router_.queued() || working;
        std::vector<pollfd> sockets{{listener_,POLLIN,0}};
        for (const auto& entry:clients_) {
            const auto& c=entry.second;
            if (c.input.find('\n',c.consumed)!=std::string::npos) buffered=true;
            // Stop reading until buffered complete frames have been dispatched.
            short events=!c.read_eof && c.input.find('\n',c.consumed)==std::string::npos?POLLIN:0;
            if (!c.output.empty()) events|=POLLOUT;
            sockets.push_back({entry.first,events,0});
        }
        int result=poll(sockets.data(),sockets.size(),buffered?0:20);
        if (result<0) { if (errno==EINTR) continue; throw std::runtime_error(std::string("poll: ")+std::strerror(errno)); }
        if (sockets[0].revents&POLLIN) accept_clients();
        for (std::size_t i=1;i<sockets.size();++i) {
            int fd=sockets[i].fd; auto events=sockets[i].revents;
            if (events&(POLLIN|POLLHUP)) read_client(fd);
            process_lines(fd);
            if (events&POLLOUT) write_client(fd);
            auto& client=clients_.at(fd);
            if (events&(POLLERR|POLLNVAL)) client.closing=true;
            if (client.read_eof && client.output.empty() && client.deferred.empty() &&
                !router_.has_pending_calls(client.endpoint)) client.closing=true;
        }
        router_.drain(); router_.expire(); finish_deliveries(); close_clients();
        working=work && work();
    }
}
} // namespace pendularm
