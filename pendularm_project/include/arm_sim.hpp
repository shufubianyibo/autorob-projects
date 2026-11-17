#pragma once

#include "arm_dynamics.hpp"
#include "arm_params.hpp"
#include "integrators.hpp"
#include "middleware.hpp"
#include "pid.hpp"

#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace pendularm {

class ArmSimulation {
    // 将物理推进和状态发布分开调度；暂停时仍发布状态、响应服务。
public:
    ArmSimulation(Router& router,ArmParameters& parameters);
    ~ArmSimulation();
    ArmSimulation(const ArmSimulation&)=delete;
    ArmSimulation& operator=(const ArmSimulation&)=delete;

    // 仅推进墙钟上到期的工作；返回 true 表示有积压，应尽快再运行一轮。
    bool tick();
    const State& state() const { return state_; }
    double simulation_time() const { return simulation_time_; }
    bool paused() const { return paused_; }
    void add_reset_hook(std::function<void()> hook) { reset_hooks_.push_back(std::move(hook)); }
    void add_step_hook(std::function<void()> hook) { step_hooks_.push_back(std::move(hook)); }

private:
    using Clock=std::chrono::steady_clock;
    Router& router_;
    ArmParameters& parameters_;
    Router::Endpoint endpoint_;
    State state_;
    PIDController pid_;
    Vector effort_;
    Integrator integrator_=Integrator::rk4;
    std::string integrator_name_="rk4";
    double timestep_=0.001;
    double simulation_time_=0;
    bool paused_=false;
    bool halted_=false;
    // paused 为用户暂停；halted 为数值异常停步，两者含义不同。
    Clock::time_point next_step_;
    Clock::time_point next_publish_;
    std::vector<std::function<void()>> reset_hooks_;
    std::vector<std::function<void()>> step_hooks_;

    void receive(const Json& message);
    void respond(const Json& request,const std::string& service,Json values,
                 bool result,const std::string& status="");
    void publish_state();
    void reset_schedule(Clock::time_point now);
    void receive_trajectory(const Json& message);
};

} // namespace pendularm
