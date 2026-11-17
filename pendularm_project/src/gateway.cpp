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
// TCP 是字节流：用换行分隔 JSON，不能假设一次 recv 就收到一条完整消息。
// 非阻塞 socket + poll + 输入/输出队列，使慢客户端不会拖住全部节点。
namespace {
constexpr std::size_t max_frame=4*1024*1024;
constexpr std::size_t max_output=8*1024*1024;
constexpr std::size_t io_budget=64*1024;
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
Gateway::~Gateway() {
    // 断开会通知其他客户端；统一标记后再清理，避免遍历途中破坏客户端表。
    for (auto& entry:clients_) entry.second.closing=true;
    close_clients();
    if (listener_>=0) close(listener_);
}
void Gateway::accept_clients() {
    for (int count=0;count<32;++count) {
        int fd=accept(listener_,nullptr,nullptr);
        if (fd<0) {
            if (errno==EINTR) continue;
            if (errno==EAGAIN || errno==EWOULDBLOCK) return;
            // accept 资源耗尽也不能让已有连接的服务进程退出。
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
void Gateway::enqueue(int fd,const Json& message,Router::Delivery delivery) {
    // 队列按字节限额：不读取消息的客户端只能占用有限内存。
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
void Gateway::read_client(int fd) {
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
void Gateway::process_lines(int fd) {
    // 保留未收齐的尾部；同一次 recv 中的多条完整帧按到达顺序逐一处理。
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
        // 每条发布后先投递，再处理后续订阅变化，保持消息顺序且不重放历史。
        router_.drain();
    }
    if (c.consumed) { c.input.erase(0,c.consumed); c.consumed=0; }
}
void Gateway::write_client(int fd) {
    // send 可以只写出部分内容；offset 记录当前帧进度，写完后才确认投递。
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
void Gateway::run(const volatile std::sig_atomic_t& stop,const std::function<bool()>& work) {
    bool working=false;
    while (!stop) {
        bool buffered=router_.queued() || working;
        std::vector<pollfd> sockets{{listener_,POLLIN,0}};
        for (const auto& entry:clients_) {
            const auto& c=entry.second;
            if (c.input.find('\n',c.consumed)!=std::string::npos) buffered=true;
            // 先处理已缓冲的完整帧，再读取新字节，避免输入不断增长。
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
                // 读侧 EOF 可能只是客户端 shutdown(SHUT_WR)，待响应不能提前丢弃。
                !router_.has_pending_calls(client.endpoint)) client.closing=true;
        }
        router_.drain(); router_.expire(); finish_deliveries(); close_clients();
        working=work && work();
    }
}
} // namespace pendularm
