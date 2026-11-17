#include "integrators.hpp"
#include <cmath>
#include <stdexcept>

namespace pendularm {
// 四种方法都积分同一个一阶状态 y=(q,v)，其导数为 y'=(v,a(t,q,v))。
// checkpoint 和实时仿真共用本文件；时间、位置、速度的子阶段必须一起更新。
Integrator parse_integrator(const std::string& name) {
    if (name=="euler") return Integrator::euler;
    if (name=="midpoint") return Integrator::midpoint;
    if (name=="verlet") return Integrator::verlet;
    if (name=="rk4") return Integrator::rk4;
    throw std::invalid_argument("unknown integrator: "+name);
}
namespace {
State shifted(const State& s,const State& derivative,double h) {
    // 构造试探状态，保留原始 s；RK4 的各阶段不能把上一阶段直接当作新起点。
    State result=s;
    for (std::size_t i=0;i<s.q.size();++i) {
        result.q[i]+=h*derivative.q[i]; result.v[i]+=h*derivative.v[i];
    }
    return result;
}
}
State step(Integrator method,double t,double dt,const State& s,const Acceleration& acceleration) {
    if (s.q.empty() || s.q.size()!=s.v.size()) throw std::invalid_argument("state dimensions must match and be nonempty");
    if (!std::isfinite(t) || !std::isfinite(dt) || dt<=0 || !std::isfinite(t+dt))
        throw std::invalid_argument("integration time and positive dt must be finite");
    auto derivative=[&](double time,const State& at) {
        // derivative.q 是速度，derivative.v 是加速度；两个向量的物理意义不同。
        auto a=acceleration(time,at.q,at.v);
        if (a.size()!=s.q.size()) throw std::invalid_argument("acceleration dimension mismatch");
        return State{at.v,std::move(a)};
    };
    auto k1=derivative(t,s);
    // 显式 Euler：位置使用旧速度。先更新速度再更新位置会变成另一种算法。
    if (method==Integrator::euler) return shifted(s,k1,dt);
    if (method==Integrator::midpoint) {
        // 先估计半步状态，再在 t+dt/2 求导，以中点导数推进完整一步。
        auto middle=shifted(s,k1,dt/2);
        return shifted(s,derivative(t+dt/2,middle),dt);
    }
    if (method==Integrator::verlet) {
        // velocity Verlet：位置带 1/2*a*dt^2；预测速度供含速度的力计算使用。
        State predicted=s;
        for (std::size_t i=0;i<s.q.size();++i) {
            predicted.q[i]=s.q[i]+s.v[i]*dt+0.5*k1.v[i]*dt*dt;
            predicted.v[i]=s.v[i]+k1.v[i]*dt;
        }
        auto k2=derivative(t+dt,predicted);
        // 新速度使用起点与预测终点的加速度均值，不能只用其中一个。
        for (std::size_t i=0;i<s.q.size();++i) predicted.v[i]=s.v[i]+0.5*(k1.v[i]+k2.v[i])*dt;
        return predicted;
    }
    if (method!=Integrator::rk4) throw std::invalid_argument("invalid integrator enum");
    auto k2=derivative(t+dt/2,shifted(s,k1,dt/2));
    // k2/k3 同在半步时刻，但试探状态不同；k4 在完整一步时刻。
    auto k3=derivative(t+dt/2,shifted(s,k2,dt/2));
    auto k4=derivative(t+dt,shifted(s,k3,dt));
    State result=s;
    for (std::size_t i=0;i<s.q.size();++i) {
        // 经典 RK4 的权重为 1:2:2:1，位置和速度均除以 6。
        result.q[i]+=dt*(k1.q[i]+2*k2.q[i]+2*k3.q[i]+k4.q[i])/6;
        result.v[i]+=dt*(k1.v[i]+2*k2.v[i]+2*k3.v[i]+k4.v[i])/6;
    }
    return result;
}
}
