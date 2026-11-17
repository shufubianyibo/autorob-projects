#pragma once

#include "arm_sim.hpp"
#include "kinematics.hpp"
#include "middleware.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <random>
#include <string>

namespace pendularm {

class IKTrial {
    // 用 action 服务/反馈/结果驱动随机目标试验，并发布统计状态。
public:
    IKTrial(Router& router,ArmSimulation& simulation);
    ~IKTrial();
    IKTrial(const IKTrial&)=delete;
    IKTrial& operator=(const IKTrial&)=delete;

    void tick();
    void on_reset();

private:
    using Clock=std::chrono::steady_clock;
    Router& router_;
    ArmSimulation& simulation_;
    Router::Endpoint endpoint_;
    std::mt19937_64 random_{0x50454e44554c4152ULL};
    // 固定种子方便复现；采样分布和具体随机目标不属于必须匹配的接口行为。
    std::uint64_t next_call_=1;

    bool running_=false;
    double duration_=30;
    double epsilon_=0.03;
    double success_hold_=0.25;
    std::uint64_t targets_reached_=0;
    Clock::time_point started_{};
    // Trial 的总计时使用单调墙钟；与 action 的仿真时间停留判据区分。
    Clock::time_point next_status_{};
    double elapsed_=0;

    std::optional<std::string> goal_id_;
    std::optional<IKTarget> target_;
    std::optional<double> error_;
    std::optional<Vector> desired_positions_;
    std::size_t expected_joint_count_=0;
    std::string action_status_="idle";

    std::optional<std::string> awaiting_id_;
    std::optional<Json> internal_response_;

    void receive(const Json& message);
    void respond(const Json& request,const std::string& service,Json values,
                 bool result,const std::string& status="");
    Json call_service(const std::string& service,Json args);
    bool submit_target();
    void handle_feedback(const Json& payload);
    void handle_result(const Json& payload);
    void publish_status();
    void clear_flight();
    void stop_internal(bool cancel,bool publish);
    double current_elapsed(Clock::time_point now=Clock::now()) const;
    Json settings() const;
};

} // namespace pendularm
