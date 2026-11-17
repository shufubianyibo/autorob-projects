#include "pid.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace pendularm;

namespace {
void check(bool condition,const char* message) {
    if (!condition) throw std::runtime_error(message);
}
void near(double actual,double expected,double tolerance,const char* message) {
    if (!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
        throw std::runtime_error(message);
}
}

int main() {
    // 用不同关节增益和非零目标速度手算输出，避免对称数据掩盖索引或 D 项错误。
    PIDController pid(2);
    check(!pid.enabled(),"PID must start disabled");
    check(pid.kp()==Vector({100,100}) && pid.ki()==Vector({20,20}) &&
          pid.kd()==Vector({20,20}),"default gains");
    check(pid.update({0,0},{0,0},.1)==Vector({0,0}),"disabled effort");
    check(pid.integral()==Vector({0,0}),"disabled integral advanced");

    pid.set_kp({2,3}); pid.set_ki({4,5}); pid.set_kd({6,7});
    pid.set_target({1,-2},{.5,-.5});
    pid.set_enabled(true);
    auto effort=pid.update({.25,-1},{.1,-.2},.2);
    near(pid.integral()[0],.15,1e-14,"joint 1 integral");
    near(pid.integral()[1],-.2,1e-14,"joint 2 integral");
    near(effort[0],4.5,1e-14,"P+I+D joint 1");
    near(effort[1],-6.1,1e-14,"P+I+D joint 2");

    const auto accumulated=pid.integral();
    // 状态序列比单次输出更重要：调增益、重复启用、重新启用有不同积分语义。
    pid.set_kp({0,0}); pid.set_ki({1,1}); pid.set_kd({0,0});
    check(pid.integral()==accumulated,"gain update reset integral");
    pid.set_enabled(true);
    check(pid.integral()==accumulated,"redundant enable reset integral");

    pid.set_target({1000,-1000},{0,0});
    effort=pid.update({0,0},{0,0},1);
    check(pid.integral()==Vector({100,-100}),"anti-windup clamp");
    check(effort==Vector({100,-100}),"clamped integral effort");

    pid.set_enabled(false);
    check(pid.update({0,0},{0,0},1)==Vector({0,0}),"disabled output after use");
    check(pid.integral()==Vector({100,-100}),"disabled update changed integral");
    pid.set_enabled(true);
    check(pid.integral()==Vector({0,0}),"false-to-true enable did not clear integral");

    pid.set_target({9,8},{7,6});
    pid.update({0,0},{0,0},.1);
    pid.reset({.2,.3});
    check(pid.target_position()==Vector({.2,.3}),"reset position setpoint");
    check(pid.target_velocity()==Vector({0,0}),"reset velocity setpoint");
    check(pid.integral()==Vector({0,0}),"reset integral");

    const auto kp=pid.kp();
    try { pid.set_kp({1}); check(false,"accepted wrong gain length"); }
    catch (const std::invalid_argument&) {}
    try { pid.set_kp({1,-1}); check(false,"accepted negative gain"); }
    catch (const std::invalid_argument&) {}
    check(pid.kp()==kp,"invalid gain mutated state");

    std::cout<<"PID law, clamp, transitions, gain preservation and reset checks passed\n";
}
