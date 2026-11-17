// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "gateway.hpp"
#include "param_server.hpp"
#include "robot_state_publisher.hpp"
#include "robot_world_state_publisher.hpp"
#include <csignal>
#include <iostream>

namespace {
volatile std::sig_atomic_t stopped = 0;
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
void stop(int) { stopped = 1; }
}

// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
int main() {
    // 评分入口只启动网关、参数服务和两个 FK 节点；机器人和运动由外部测试输入。
    // demo 的舵机/FSM 若混入这里，会与测试争抢 joint_states 或 robot_description。
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    try {
        pendularm::Router router;
        project3::ParamServer parameters(router);
        project3::RobotStatePublisher state_publisher(router);
        project3::RobotWorldStatePublisher world_publisher(router);
        pendularm::Gateway gateway(router);
        std::cout << "Project 3 FK runtime ready on 127.0.0.1:9095" << std::endl;
        gateway.run(stopped, [&] {
            state_publisher.tick();
            // 先投递局部 TF 给 world 节点，再调用 world.tick，避免发布无谓的旧世界快照。
            router.drain();
            world_publisher.tick();
            return false;
        });
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
