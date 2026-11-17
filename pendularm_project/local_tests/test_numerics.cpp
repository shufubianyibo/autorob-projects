#include "checkpoint.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace pendularm;
void check(bool ok,const std::string& why) { if (!ok) throw std::runtime_error(why); }
void near(double actual,double expected,double tolerance,const std::string& why) {
    check(std::isfinite(actual) && std::abs(actual-expected)<=tolerance,
          why+": actual="+std::to_string(actual)+" expected="+std::to_string(expected));
}
template<class F> void rejects(F f) {
    bool failed=false; try { f(); } catch (const std::exception&) { failed=true; }
    check(failed,"expected rejection");
}
State integrate(Integrator method,int count,const Acceleration& acceleration,State s={{0},{0}}) {
    double dt=1.0/count;
    for (int i=0;i<count;++i) s=step(method,i*dt,dt,s,acceleration);
    return s;
}
int main() {
    // 先测解析优先级和非法输入，再测积分；避免把表达式 bug 误判为积分器 bug。
    for (auto test: {std::pair<const char*,double>{"2^3^2",512}, {"-2^2",4},
        {"-(2^2)",-4},{"2^-2",.25},{"8/4/2",1},{"8-4-2",2},{"--t",.3},
        {"t^2+3*t-1",-.01},{".5 + 1. + 2e-1",1.7},
        {"sin(t)",std::sin(.3)},{"cos(t)",std::cos(.3)},{"tan(t)",std::tan(.3)},
        {"exp(t)",std::exp(.3)},{"sqrt(4)",2},{"ln(exp(2))",2},{"abs(-3)",3},
        {" 2 * (t + 1) \n",2.6}})
        near(Expression(test.first).evaluate(.3),test.second,1e-13,test.first);
    for (auto invalid:{"", " ", "(", "t)", "1 2", "t t", "2t", "sin t", "sin()", "sin(t,2)",
                      "1+", "2**3", "foo(t)", "t$", "1e", ".", "1..2", "()", "t_1", "nan", "+t"})
        rejects([&]{Expression expression(invalid);});
    rejects([]{Expression expression(std::string(130,'(')+"t"+std::string(130,')'));});
    rejects([]{Expression expression(std::string(9000,' '));});
    check(std::isnan(Expression("sqrt(-1)").evaluate(0)),"domain error lost");
    check(std::isinf(Expression("1/0").evaluate(0)),"division by zero lost");
    rejects([]{parse_integrator("RK4");});
    for (auto method:{Integrator::euler,Integrator::midpoint,Integrator::verlet,Integrator::rk4}) {
        auto constant=[](double,const auto&,const auto&){return std::vector<double>{2};};
        auto s=integrate(method,20,constant,{{3},{-2}});
        near(s.v[0],0,1e-13,"constant velocity");
        near(s.q[0],method==Integrator::euler?1.95:2,1e-13,"constant position");
        auto ramp=[](double t,const auto&,const auto&){return std::vector<double>{t};};
        s=integrate(method,20,ramp);
        near(s.v[0],method==Integrator::euler?.475:.5,1e-13,"ramp velocity");
        if (method==Integrator::rk4) near(s.q[0],1.0/6,1e-13,"RK4 ramp position");
        else {
            double coarse=std::abs(s.q[0]-1.0/6);
            double fine=std::abs(integrate(method,40,ramp).q[0]-1.0/6);
            near(coarse/fine,method==Integrator::euler?2:4,.08,"ramp convergence");
        }
        auto sine=[](double t,const auto&,const auto&){return std::vector<double>{std::sin(t)};};
        auto coarse=integrate(method,10,sine), fine=integrate(method,20,sine);
        double ratio=std::abs(coarse.q[0]-(1-std::sin(1)))/std::abs(fine.q[0]-(1-std::sin(1)));
        double expected=method==Integrator::rk4?16:method==Integrator::euler?2:4;
        near(ratio,expected,1.0,"sin convergence order");
        // 既要测阶段时间，也要测阶段状态：双频振子暴露索引错，阻尼暴露速度阶段错。
        auto oscillator=[](double,const auto& q,const auto&){return std::vector<double>{-q[0],-4*q[1]};};
        auto vector=integrate(method,1000,oscillator,{{1,2},{0,0}});
        near(vector.q[0],std::cos(1),.003,"oscillator coordinate 1");
        near(vector.q[1],2*std::cos(2),.006,"oscillator coordinate 2");
        auto damping=[](double,const auto&,const auto& v){return std::vector<double>{-v[0]};};
        auto damped=integrate(method,1000,damping,{{0},{1}});
        near(damped.q[0],1-std::exp(-1),.001,"velocity-dependent force position");
        near(damped.v[0],std::exp(-1),.001,"velocity-dependent force velocity");
        std::vector<double> times;
        step(method,2,.2,{{0},{0}},[&](double t,const auto&,const auto&){times.push_back(t); return std::vector<double>{t};});
        std::vector<double> expected_times=method==Integrator::euler?std::vector<double>{2}:
            method==Integrator::midpoint?std::vector<double>{2,2.1}:
            method==Integrator::verlet?std::vector<double>{2,2.2}:std::vector<double>{2,2.1,2.1,2.2};
        check(times==expected_times,"wrong integrator stage times");
    }
    auto zero=[](double,const auto&,const auto&){return std::vector<double>{0};};
    rejects([&]{step(Integrator::euler,0,0,{{0},{0}},zero);});
    rejects([&]{step(Integrator::rk4,0,1,{{0,0},{0}},zero);});
    rejects([&]{step(Integrator::rk4,0,1,{{0,0},{0,0}},zero);});
    // 直接使用 Router 测确定性的取消与请求隔离，不依赖 TCP 或墙钟等待。
    Router router; Checkpoint checkpoint(router); std::vector<Json> replies;
    auto caller=router.connect([&](const Json& m){replies.push_back(m);});
    auto args=Json::Object{{"function","t"},{"x0",Json::number(0)},{"dt",Json::number(.1)},
                         {"steps",Json::number(100000)},{"integrator","rk4"}};
    router.receive(caller,Json::Object{{"op","call_service"},{"service","/arm_sim/integration_step"},{"id","cancel"},{"args",args}});
    check(checkpoint.tick(),"large job did not yield");
    check(replies.empty(),"large job finished in one tick");
    router.disconnect(caller);
    check(!checkpoint.tick(),"disconnected job was not discarded");
    auto second=router.connect([&](const Json& m){replies.push_back(m);});
    args["steps"]=Json::number(10);
    for (auto id:{"a","b"}) router.receive(second,Json::Object{{"op","call_service"},{"service","/arm_sim/integration_step"},{"id",id},{"args",args}});
    while (checkpoint.tick()) {}
    check(replies.size()==2,"independent requests not completed");
    for (const auto& reply:replies) {
        check(reply.at("result").boolean(),"valid request failed");
        near(reply.at("values").at("positions").array().back().number(),1.0/6,1e-13,"service ramp");
    }
    std::cout<<"Expression, integrator accuracy/stages, vector state, and checkpoint lifecycle checks passed\n";
}
