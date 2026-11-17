#pragma once
#include <functional>
#include <string>
#include <vector>

namespace pendularm {
enum class Integrator { euler, midpoint, verlet, rk4 };
Integrator parse_integrator(const std::string& name);
struct State { std::vector<double> q, v; };
// q 为位置/关节角，v 为对应速度；Acceleration 接收 (t,q,v)，返回同维加速度。
using Acceleration=std::function<std::vector<double>(double,const std::vector<double>&,
                                                    const std::vector<double>&)>;
// 无内部 PID 或机械臂状态；step 返回新状态，调用者提供加速度函数。
State step(Integrator method,double t,double dt,const State& state,const Acceleration& acceleration);
}
