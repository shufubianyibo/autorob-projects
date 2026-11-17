#include "ik_action.hpp"
#include "kinematics.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace pendularm;

namespace {
constexpr double pi=3.14159265358979323846;
void check(bool condition,const char* message) {
    if (!condition) throw std::runtime_error(message);
}
void near(double actual,double expected,double tolerance,const char* message) {
    if (!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
        throw std::runtime_error(message);
}
void round_trip(const IKTarget& target,const Vector& lengths,double tolerance=1e-11) {
    // 不断言某一组固定关节角：两种肘部支路都合法，应验证 FK(IK(target))。
    const auto positions=Kinematics::solve(target,lengths);
    const auto pose=Kinematics::forward(positions,lengths);
    near(pose.x,target.x,tolerance,"round-trip x");
    near(pose.y,target.y,tolerance,"round-trip y");
    if (lengths.size()==3)
        near(std::remainder(pose.phi-target.phi.value_or(0),2*pi),0,tolerance,
             "round-trip phi");
}
template<class Function>
void rejects(Function function,const char* message) {
    try { function(); throw std::runtime_error(message); }
    catch (const std::invalid_argument&) {}
}
}

int main() {
    for (const IKTarget& target: {IKTarget{1.1,.4,std::nullopt},
                                 IKTarget{2,0,1.7},IKTarget{.5,0,-2}})
        round_trip(target,{1,1});
    round_trip({0,0,std::nullopt},{1,1});
    round_trip({.6,0,std::nullopt},{1.3,.7});
    round_trip({2,0,std::nullopt},{1.3,.7});
    rejects([]{Kinematics::solve({2.01,0,std::nullopt},{1,1});},"accepted outer target");
    rejects([]{Kinematics::solve({.5,0,std::nullopt},{2,1});},"accepted inner target");

    round_trip({1.4,.2,.3},{1,.8,.5});
    round_trip({1.2,.1,std::nullopt},{1,.8,.5});
    // 腕点恰好位于前两杆的内/外边界，不能因浮点误差错误拒绝。
    round_trip({2.3,0,0},{1,.8,.5});
    round_trip({.7,0,0},{1,.8,.5});
    rejects([]{Kinematics::solve({2.3,0,pi},{1,.8,.5});},
            "accepted unreachable oriented wrist");

    const auto pose=Kinematics::forward({.2,-.4,.7},{1,.8,.5});
    near(pose.phi,.5,1e-14,"forward orientation");
    rejects([]{Kinematics::forward({0},{1});},"accepted wrong FK dimension");

    DwellTracker dwell(.1,.25);
    // 显式提供时间点，测试连续停留、越界重置、hold=0；无需真实 sleep。
    check(!dwell.update(1.0,.2),"outside epsilon reached");
    check(!dwell.update(1.1,.05),"entered epsilon too early");
    check(!dwell.update(1.3,.05),"dwell completed too early");
    check(dwell.update(1.35,.05),"dwell did not complete");
    dwell.reset();
    check(!dwell.update(2.0,.05),"reset dwell retained state");
    check(!dwell.update(2.2,.11),"outside excursion did not reset dwell");
    check(!dwell.update(3.0,.05),"re-entry completed immediately");
    check(dwell.update(3.25,.05),"re-entry dwell did not complete");
    DwellTracker immediate(.1,0);
    check(immediate.update(0,.1),"zero hold did not complete on boundary");

    std::cout<<"Closed-form IK/FK boundaries and deterministic dwell checks passed\n";
}
