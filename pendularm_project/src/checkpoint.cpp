#include "checkpoint.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pendularm {
// 独立的单自由度积分服务：x''=f(t)，每个请求有自己的状态，绝不改实时机械臂。
namespace {
constexpr const char* service="/arm_sim/integration_step";
const Json& required(const Json& args,const std::string& key) {
    auto value=args.find(key);
    if (!value) throw std::invalid_argument("missing argument: "+key);
    return *value;
}
double number(const Json& args,const std::string& key) {
    const auto& value=required(args,key);
    if (!value.is_number()) throw std::invalid_argument(key+" must be a finite number");
    return value.number();
}
std::string text(const Json& args,const std::string& key) {
    const auto& value=required(args,key);
    if (!value.is_string()) throw std::invalid_argument(key+" must be a string");
    return value.string();
}
}
Checkpoint::Checkpoint(Router& router) : router_(router) {
    endpoint_=router_.connect([this](const Json& m) { receive(m); });
    router_.receive(endpoint_,Json::Object{{"op","advertise_service"},{"service",service},{"type","arm_sim/IntegrationStep"}});
}
Checkpoint::~Checkpoint() { router_.disconnect(endpoint_); }
void Checkpoint::reply(const std::string& id,Json values,bool result,const std::string& status) {
    router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service",service},
        {"id",id},{"values",std::move(values)},{"result",result},{"status",status}});
}
void Checkpoint::receive(const Json& message) {
    if (message.at("op").string()!="call_service") return;
    auto id=message.at("id").string();
    try {
        const auto& args=message.at("args");
        if (!args.is_object()) throw std::invalid_argument("args must be an object");
        auto method=parse_integrator(text(args,"integrator"));
        double dt=number(args,"dt"), count=number(args,"steps"), x=number(args,"x0");
        double v=args.find("xdot0")?number(args,"xdot0"):0;
        if (dt<=0) throw std::invalid_argument("dt must be positive");
        if (count<=0 || std::floor(count)!=count || count>max_steps)
            throw std::invalid_argument("steps must be an integer from 1 to 100000");
        if (!std::isfinite(count*dt)) throw std::invalid_argument("final time must be finite");
        auto steps=static_cast<std::size_t>(count);
        if (jobs_.size()>=8 || reserved_steps_+steps>200000)
            throw std::invalid_argument("checkpoint capacity exceeded; retry after pending jobs finish");
        Expression expression(text(args,"function"));
        Job job{id,std::move(expression),method,dt,steps,0,State{{x},{v}}, {}, {}, {}};
        // steps 步对应 steps+1 个样本；下标 0 必须保留 t=0 的初始位置和速度。
        job.times.reserve(steps+1); job.positions.reserve(steps+1); job.velocities.reserve(steps+1);
        job.times.push_back(Json::number(0)); job.positions.push_back(Json::number(x)); job.velocities.push_back(Json::number(v));
        jobs_.push_back(std::move(job)); reserved_steps_+=steps;
    } catch (const std::exception& e) { reply(id,Json::Object{},false,e.what()); }
}
bool Checkpoint::tick() {
    // 分批轮转作业并限制每轮预算，防止长积分请求阻塞网络和实时仿真。
    const auto deadline=Router::Clock::now()+std::chrono::milliseconds(2);
    std::size_t budget=256;
    while (!jobs_.empty() && budget && Router::Clock::now()<deadline) {
        Job job=std::move(jobs_.front()); jobs_.pop_front();
        if (!router_.continue_call(endpoint_,job.id)) { reserved_steps_-=job.steps; continue; }
        // 调用者已断开时丢弃作业并归还容量；活跃作业会续期路由器的超时。
        try {
            auto acceleration=[&](double t,const std::vector<double>&,const std::vector<double>&) {
                return std::vector<double>{job.expression.evaluate(t)};
            };
            std::size_t batch=std::min<std::size_t>(32,budget);
            while (batch-- && job.completed<job.steps) {
                job.state=step(job.method,job.completed*job.dt,job.dt,job.state,acceleration);
                ++job.completed; --budget;
                job.times.push_back(Json::number(job.completed*job.dt));
                // 积分内部保留 IEEE NaN/inf；JSON 不支持这些字面量，输出转为 null。
                job.positions.push_back(Json::number(job.state.q[0]));
                job.velocities.push_back(Json::number(job.state.v[0]));
                if (Router::Clock::now()>=deadline) break;
            }
            if (job.completed==job.steps) {
                reserved_steps_-=job.steps;
                reply(job.id,Json::Object{{"times",std::move(job.times)},
                    {"positions",std::move(job.positions)},{"velocities",std::move(job.velocities)}},true,"");
            } else jobs_.push_back(std::move(job));
        } catch (const std::exception& e) {
            reserved_steps_-=job.steps; reply(job.id,Json::Object{},false,e.what());
        }
    }
    return !jobs_.empty();
}
}
