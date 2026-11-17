#pragma once

#include "arm_sim.hpp"
#include "kinematics.hpp"
#include "middleware.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace pendularm {

class DwellTracker {
    // 记录连续进入误差球的仿真时刻；越界重置，不累计多次短暂经过的时间。
public:
    DwellTracker(double epsilon,double hold);
    bool update(double simulation_time,double distance);
    void reset();
private:
    double epsilon_;
    double hold_;
    std::optional<double> inside_since_;
};

class IKAction {
    // 最多一个活动目标；验证新目标后才能抢占，终态结果只发布一次。
public:
    IKAction(Router& router,const ArmParameters& parameters,const IKNode& ik,
             ArmSimulation& simulation);
    ~IKAction();
    IKAction(const IKAction&)=delete;
    IKAction& operator=(const IKAction&)=delete;

    void tick();
    void on_reset();

private:
    struct Goal {
        std::string id;
        IKTarget target;
        Vector positions;
        double epsilon;
        double success_hold;
        double start_time;
        DwellTracker dwell;
    };

    Router& router_;
    const ArmParameters& parameters_;
    const IKNode& ik_;
    ArmSimulation& simulation_;
    Router::Endpoint endpoint_;
    std::optional<Goal> active_;
    std::uint64_t next_goal_=1;
    double last_tick_time_=-1;

    void receive(const Json& message);
    void respond(const Json& request,const std::string& service,Json values,
                 bool result,const std::string& status="");
    void publish(const std::string& topic,Json payload);
    void publish_command(const Goal& goal);
    double distance(const Goal& goal) const;
    void finish(const std::string& outcome,double final_distance);
};

} // namespace pendularm
