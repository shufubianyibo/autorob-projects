#include <arpa/inet.h>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

// 独立的一次性客户端：连接已有运行时，发布一张 4x4 示例地图后退出。
int main() {
    std::signal(SIGPIPE, SIG_IGN);
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        std::cerr << "Unable to create TCP socket: " << std::strerror(errno) << '\n';
        return 1;
    }
    timeval timeout{2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(9095);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        std::cerr << "Cannot connect to 127.0.0.1:9095: " << std::strerror(errno) << '\n';
        close(fd);
        return 1;
    }
    const std::string messages =
        "{\"op\":\"advertise\",\"topic\":\"/map\",\"type\":\"nav_msgs/OccupancyGrid\"}\n"
        "{\"op\":\"publish\",\"topic\":\"/map\",\"msg\":{"
        "\"header\":{\"frame_id\":\"map\"},"
        "\"info\":{\"resolution\":0.5,\"width\":4,\"height\":4,"
        "\"origin\":{\"position\":{\"x\":-1,\"y\":2,\"z\":0},"
        "\"orientation\":{\"x\":0,\"y\":0,\"z\":0,\"w\":1}}},"
        "\"data\":[0,0,0,0,0,100,100,0,0,0,0,0,0,0,0,0]}}\n";
    // TCP send 可能只发送部分字节，必须循环发送剩余部分。
    std::size_t sent = 0;
    while (sent < messages.size()) {
        const ssize_t n = send(fd, messages.data() + sent, messages.size() - sent, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) {
            std::cerr << "Failed to publish map: " << std::strerror(errno) << '\n';
            close(fd);
            return 1;
        }
        sent += static_cast<std::size_t>(n);
    }
    // The protocol has no publish acknowledgment. Closing after the full send
    // leaves the queued newline-delimited publication for the server to consume.
    close(fd);
    std::cout << "Published one occupancy grid on /map\n";
    return 0;
}
