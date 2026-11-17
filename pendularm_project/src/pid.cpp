#include "pid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace pendularm {
// 每个关节独立计算 PID 力矩；机械臂关节之间的物理耦合由动力学负责。
// 单位：位置 rad、速度 rad/s、dt 秒、输出关节力矩 N·m。

PIDController::PIDController(std::size_t joints,double integral_limit)
    : kp_(joints,100),ki_(joints,20),kd_(joints,20),integral_(joints,0),
      target_position_(joints,0),target_velocity_(joints,0),
      integral_limit_(integral_limit) {
    if (joints==0 || !std::isfinite(integral_limit_) || integral_limit_<=0)
        throw std::invalid_argument("PID dimensions and integral limit must be positive");
}

void PIDController::validate_vector(const Vector& values,const char* name,bool nonnegative) const {
    if (values.size()!=kp_.size())
        throw std::invalid_argument(std::string(name)+" must contain one value per joint");
    for (double value:values)
        if (!std::isfinite(value) || (nonnegative && value<0))
            throw std::invalid_argument(std::string(name)+" values must be finite"+
                                        (nonnegative?" and nonnegative":""));
}

void PIDController::set_kp(const Vector& values) {
    // 先验证整个字段，再提交；调增益不清积分，便于保留控制器当前状态。
    validate_vector(values,"kp",true); kp_=values;
}
void PIDController::set_ki(const Vector& values) {
    validate_vector(values,"ki",true); ki_=values;
}
void PIDController::set_kd(const Vector& values) {
    validate_vector(values,"kd",true); kd_=values;
}

void PIDController::set_enabled(bool enabled) {
    // 仅 false→true 清积分；重复 enable(true) 不能破坏正在积累的积分。
    if (enabled && !enabled_) std::fill(integral_.begin(),integral_.end(),0);
    enabled_=enabled;
}

void PIDController::set_target(const Vector& position,const Vector& velocity) {
    validate_vector(position,"target position",false);
    validate_vector(velocity,"target velocity",false);
    target_position_=position;
    target_velocity_=velocity;
}

void PIDController::reset(const Vector& position) {
    // 同时复位目标位置、目标速度和积分，避免复位后继续追逐旧目标。
    validate_vector(position,"reset position",false);
    target_position_=position;
    std::fill(target_velocity_.begin(),target_velocity_.end(),0);
    std::fill(integral_.begin(),integral_.end(),0);
}

Vector PIDController::update(const Vector& position,const Vector& velocity,double dt) {
    validate_vector(position,"position",false);
    validate_vector(velocity,"velocity",false);
    if (!std::isfinite(dt) || dt<=0) throw std::invalid_argument("PID dt must be positive and finite");
    Vector effort(position.size(),0);
    // 禁用时输出零，而且不推进积分；暂停时仿真层根本不调用 update。
    if (!enabled_) return effort;
    for (std::size_t i=0;i<position.size();++i) {
        const double position_error=target_position_[i]-position[i];
        // D 项直接使用“目标速度−实测速度”，不是位置误差的有限差分。
        const double velocity_error=target_velocity_[i]-velocity[i];
        integral_[i]=std::clamp(integral_[i]+position_error*dt,
                                -integral_limit_,integral_limit_);
        // 积分必须乘 dt 且双向限幅；否则改变步长会改变积分的物理含义。
        effort[i]=kp_[i]*position_error+ki_[i]*integral_[i]+kd_[i]*velocity_error;
        if (!std::isfinite(effort[i])) throw std::runtime_error("nonfinite PID effort");
    }
    return effort;
}

} // namespace pendularm
