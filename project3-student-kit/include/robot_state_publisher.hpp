#pragma once
#include "middleware.hpp"
#include "robot.hpp"
#include <optional>
namespace project3 {
// 中文导读：参数版本驱动模型重载，joint_states 驱动局部 TF，tick 保证周期输出。
class RobotStatePublisher {
public:
    explicit RobotStatePublisher(pendularm::Router& router);
    ~RobotStatePublisher();
    RobotStatePublisher(const RobotStatePublisher&)=delete;
    RobotStatePublisher& operator=(const RobotStatePublisher&)=delete;
    void tick();
private:
    pendularm::Router& router_;
    pendularm::Router::Endpoint endpoint_;
    pendularm::Router::Clock::time_point next_poll_{};
    pendularm::Router::Clock::time_point next_publish_{};
    pendularm::Json tf_message_;
    pendularm::Json processed_version_, loaded_version_=pendularm::Json::number(0);
    // 拒绝新描述时 processed 前进、loaded 不变；tf_message_ 仍是旧模型的完整动态快照。
    std::optional<Robot> robot_;
    void receive(const pendularm::Json& message);
    void receive_joint_state(const pendularm::Json& message);
};
}
