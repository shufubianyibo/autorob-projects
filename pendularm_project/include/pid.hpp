#pragma once

#include "arm_dynamics.hpp"

#include <cstddef>

namespace pendularm {

class PIDController {
    // 独立关节 PID：tau=kp*位置误差+ki*限幅积分+kd*速度误差。
    // 初始禁用；重启清积分，调增益保留积分，reset 同时更新目标。
public:
    explicit PIDController(std::size_t joints,double integral_limit=100.0);

    const Vector& kp() const { return kp_; }
    const Vector& ki() const { return ki_; }
    const Vector& kd() const { return kd_; }
    const Vector& integral() const { return integral_; }
    const Vector& target_position() const { return target_position_; }
    const Vector& target_velocity() const { return target_velocity_; }
    bool enabled() const { return enabled_; }
    double integral_limit() const { return integral_limit_; }

    void set_kp(const Vector& values);
    void set_ki(const Vector& values);
    void set_kd(const Vector& values);
    void set_enabled(bool enabled);
    void set_target(const Vector& position,const Vector& velocity);
    void reset(const Vector& position);
    Vector update(const Vector& position,const Vector& velocity,double dt);

private:
    Vector kp_,ki_,kd_;
    Vector integral_,target_position_,target_velocity_;
    double integral_limit_;
    bool enabled_=false;

    void validate_vector(const Vector& values,const char* name,bool nonnegative) const;
};

} // namespace pendularm
