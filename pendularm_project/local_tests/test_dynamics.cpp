#include "arm_dynamics.hpp"
#include "integrators.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace pendularm;

namespace {
void check(bool condition,const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
void near(double actual,double expected,double tolerance,const std::string& message) {
    if (!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
        throw std::runtime_error(message+": actual="+std::to_string(actual)+
                                 " expected="+std::to_string(expected));
}
}

int main() {
    // 二连杆闭式公式作为独立答案；不调用被测 terms() 来生成 expected。
    const Vector q{0.4,-0.7},v{0.8,-0.3},m{1.3,0.9},l{1.1,0.6};
    const double g=9.81;
    auto d=ArmDynamics::terms(q,v,m,l,g);
    const double c=std::cos(q[1]),s=std::sin(q[1]);
    near(d.mass[0][0],m[0]*l[0]*l[0]/3+
         m[1]*(l[0]*l[0]+l[1]*l[1]/3+l[0]*l[1]*c),1e-12,"M11");
    near(d.mass[0][1],m[1]*(l[1]*l[1]/3+.5*l[0]*l[1]*c),1e-12,"M12");
    near(d.mass[1][0],d.mass[0][1],1e-14,"mass symmetry");
    near(d.mass[1][1],m[1]*l[1]*l[1]/3,1e-12,"M22");
    const double h=-.5*m[1]*l[0]*l[1]*s;
    near(d.coriolis[0],h*(2*v[0]*v[1]+v[1]*v[1]),1e-12,"C1");
    near(d.coriolis[1],-h*v[0]*v[0],1e-12,"C2");
    near(d.gravity[0],g*((.5*m[0]+m[1])*l[0]*std::cos(q[0])+
         .5*m[1]*l[1]*std::cos(q[0]+q[1])),1e-12,"G1");
    near(d.gravity[1],g*.5*m[1]*l[1]*std::cos(q[0]+q[1]),1e-12,"G2");

    check(d.mass[0][0]>0 && d.mass[0][0]*d.mass[1][1]-d.mass[0][1]*d.mass[1][0]>0,
          "2-link mass matrix is not positive definite");
    for (const Vector& q3: {Vector{0,0,0},Vector{.2,-.9,1.1},Vector{-2,.4,.7}}) {
        auto t=ArmDynamics::terms(q3,{.7,-.2,.4},{1,2,.7},{.8,1.1,.5},g);
        for (std::size_t i=0;i<3;++i)
            for (std::size_t j=0;j<3;++j) near(t.mass[i][j],t.mass[j][i],1e-13,"3-link symmetry");
        // 用 Sylvester 判据检查对称小矩阵的各阶顺序主子式均为正。
        const double det2=t.mass[0][0]*t.mass[1][1]-t.mass[0][1]*t.mass[1][0];
        const double det3=t.mass[0][0]*(t.mass[1][1]*t.mass[2][2]-t.mass[1][2]*t.mass[2][1])-
            t.mass[0][1]*(t.mass[1][0]*t.mass[2][2]-t.mass[1][2]*t.mass[2][0])+
            t.mass[0][2]*(t.mass[1][0]*t.mass[2][1]-t.mass[1][1]*t.mass[2][0]);
        check(t.mass[0][0]>0 && det2>0 && det3>0,"3-link mass matrix is not positive definite");
    }

    // 重力负载应等于势能数值梯度；独立差分可暴露 G 的符号和索引错误。
    const Vector q3{.3,-.4,.8},m3{1,.7,1.2},l3{.5,1.1,.6},zero3(3,0);
    auto t3=ArmDynamics::terms(q3,zero3,m3,l3,g);
    for (std::size_t joint=0;joint<3;++joint) {
        auto plus=q3,minus=q3; constexpr double epsilon=1e-6;
        plus[joint]+=epsilon; minus[joint]-=epsilon;
        const double gradient=(ArmDynamics::potential_energy(plus,m3,l3,g)-
            ArmDynamics::potential_energy(minus,m3,l3,g))/(2*epsilon);
        near(t3.gravity[joint],gradient,2e-8,"potential gradient");
    }

    // 在非退化三连杆构型给首关节力矩，检查其他关节也被耦合加速。
    auto coupled=ArmDynamics::acceleration(q3,{.5,-.1,.2},{1,0,0},m3,l3,0);
    check(std::abs(coupled[1])>1e-4 && std::abs(coupled[2])>1e-4,"3-link effort did not couple");
    auto coriolis=ArmDynamics::terms(q3,{1,0,0},m3,l3,0).coriolis;
    check(std::abs(coriolis[1])>1e-4 || std::abs(coriolis[2])>1e-4,
          "3-link Coriolis coupling missing");

    // 无重力、无外力时，足够小步长的 RK4 应近似守恒动能；不是要求精确守恒。
    State state{{.2,-.6,.9},{.7,-.3,.2}};
    const double initial=ArmDynamics::kinetic_energy(state.q,state.v,m3,l3);
    auto acceleration=[&](double,const Vector& position,const Vector& velocity) {
        return ArmDynamics::acceleration(position,velocity,zero3,m3,l3,0);
    };
    constexpr double dt=0.0005;
    for (int i=0;i<4000;++i) state=step(Integrator::rk4,i*dt,dt,state,acceleration);
    near(ArmDynamics::kinetic_energy(state.q,state.v,m3,l3),initial,1e-9,"energy drift");

    auto solution=ArmDynamics::solve({{0,2},{3,4}},{4,11});
    near(solution[0],1,1e-14,"pivoted solve x");
    near(solution[1],2,1e-14,"pivoted solve y");
    std::cout<<"General arm dynamics formula, coupling, SPD, gravity and energy checks passed\n";
}
