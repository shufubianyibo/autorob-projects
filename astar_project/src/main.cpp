#include "autorob/gateway.hpp"
#include "autorob/astar.hpp"
#include "autorob/heap_services.hpp"
#include "autorob/hub.hpp"

#include <csignal>
#include <iostream>
#include <string>

namespace {

volatile std::sig_atomic_t stop_requested = 0;

void request_stop(int) {
    stop_requested = 1;
}

}  // namespace

// 启动顺序：注册堆服务、地图订阅、规划服务，再启动 TCP 网关。
// 信号处理器只设置停止标记，实际资源回收交给正常运行流程。
int main() {
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);

    autorob::Hub hub;
    autorob::register_heap_services(hub);
    auto maps = autorob::register_map(hub);
    autorob::register_planner(hub, maps);

    autorob::Gateway gateway(hub);
    std::string error;
    if (!gateway.start(error)) {
        std::cerr << "Runtime startup failed: " << error << '\n';
        return 1;
    }

    std::cout << "AutoRob runtime listening on 127.0.0.1:9095" << std::endl;
    if (gateway.run_until_stopped(stop_requested, error) != 0) {
        std::cerr << "Runtime failed: " << error << '\n';
        return 1;
    }
    return 0;
}
