#include "arm_sim.hpp"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace pendularm {
// 仿真层连接参数、PID、动力学和积分器；物理推进与状态发布分别调度。
namespace {

Json numbers(const Vector& values) {
    Json::Array result;
    result.reserve(values.size());
    for (double value:values) result.push_back(Json::number(value));
    return result;
}

Vector numeric_array(const Json& value,std::size_t size,const char* name,bool nonnegative=false) {
    if (!value.is_array() || value.array().size()!=size)
        throw std::invalid_argument(std::string(name)+" must contain one value per joint");
    Vector result;
    result.reserve(size);
    for (const auto& item:value.array()) {
        if (!item.is_number())
            throw std::invalid_argument(std::string(name)+" entries must be finite numbers");
        const double parsed=item.number();
        if (!std::isfinite(parsed) || (nonnegative && parsed<0))
            throw std::invalid_argument(std::string(name)+" entries must be finite"+
                                        (nonnegative?" and nonnegative":""));
        result.push_back(parsed);
    }
    return result;
}

std::chrono::steady_clock::duration duration(double seconds) {
    // 墙钟调度间隔限制在 [1μs,20ms]，但积分仍用原始 dt。
    // 仿真时间与墙钟时间不必等速；大步长的数值不稳定不应被偷偷修正。
    seconds=std::max(1e-6,std::min(seconds,0.02));
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds));
}

} // namespace

ArmSimulation::ArmSimulation(Router& router,ArmParameters& parameters)
    : router_(router),parameters_(parameters),state_{Vector(parameters.lengths().size(),0),
                                                  Vector(parameters.lengths().size(),0)},
      pid_(parameters.lengths().size()),
      effort_(parameters.lengths().size(),0) {
    endpoint_=router_.connect([this](const Json& message){receive(message);});
    for (const auto& registration:std::vector<std::pair<const char*,const char*>>{
             {"/arm_sim/set_integrator","arm_sim/SetIntegrator"},
             {"/arm_sim/pause","std_srvs/SetBool"},
             {"/arm_sim/reset","std_srvs/Trigger"},
             {"/pid_controller/enable","std_srvs/SetBool"},
             {"/pid_controller/set_gains","pid_controller/SetGains"}})
        router_.receive(endpoint_,Json::Object{{"op","advertise_service"},
            {"service",registration.first},{"type",registration.second}});
    router_.receive(endpoint_,Json::Object{{"op","advertise"},{"topic","/joint_states"},
                                            {"type","sensor_msgs/JointState"}});
    router_.receive(endpoint_,Json::Object{{"op","subscribe"},{"topic","/joint_trajectory"},
                                            {"type","trajectory_msgs/JointTrajectory"}});
    auto now=Clock::now();
    next_step_=now+duration(timestep_);
    next_publish_=now;
}

ArmSimulation::~ArmSimulation() { router_.disconnect(endpoint_); }

void ArmSimulation::respond(const Json& request,const std::string& service,Json values,
                            bool result,const std::string& status) {
    router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service",service},
        {"id",request.at("id")},{"values",std::move(values)},{"result",result},{"status",status}});
}

void ArmSimulation::reset_schedule(Clock::time_point now) {
    next_step_=now+duration(timestep_);
}

void ArmSimulation::receive_trajectory(const Json& message) {
    const auto* payload=message.find("msg");
    if (!payload || !payload->is_object()) return;
    const auto* points=payload->find("points");
    if (!points || !points->is_array() || points->array().empty()) return;
    const auto& final=points->array().back();
    // 项目只保持最后一个 waypoint，不插值，也不逐点执行轨迹。
    if (!final.is_object()) return;
    const auto* positions=final.find("positions");
    if (!positions) return;
    try {
        auto target_position=numeric_array(*positions,state_.q.size(),"positions");
        Vector target_velocity(state_.q.size(),0);
        if (const auto* velocities=final.find("velocities")) {
            try { target_velocity=numeric_array(*velocities,state_.q.size(),"velocities"); }
            catch (const std::exception&) { /* 可选速度非法时回退为全零。 */ }
        }
        pid_.set_target(target_position,target_velocity);
    } catch (const std::exception&) {
        // Topic 无服务响应；非法位置命令整体忽略，不能破坏上次有效目标。
    }
}

void ArmSimulation::receive(const Json& message) {
    if (!message.is_object()) return;
    const auto* operation=message.find("op");
    if (!operation || !operation->is_string()) return;
    if (operation->string()=="publish") {
        const auto* topic=message.find("topic");
        if (topic && topic->is_string() && topic->string()=="/joint_trajectory")
            receive_trajectory(message);
        return;
    }
    if (operation->string()!="call_service") return;
    const auto service=message.at("service").string();
    const auto& args=message.at("args");
    if (service=="/arm_sim/reset") {
        if (!args.is_object()) {
            respond(message,service,Json::Object{{"position",numbers(state_.q)},
                {"velocity",numbers(state_.v)}},false,"args must be an object");
            return;
        }
        for (const auto& hook:reset_hooks_) hook();
        // 先通知 action/trial 结束旧任务，再复位机械臂、控制器及仿真时钟。
        state_.q.assign(state_.q.size(),0);
        state_.v.assign(state_.v.size(),0);
        effort_.assign(effort_.size(),0);
        pid_.reset(state_.q);
        simulation_time_=0;
        halted_=false;
        reset_schedule(Clock::now());
        respond(message,service,Json::Object{{"position",numbers(state_.q)},
            {"velocity",numbers(state_.v)}},true);
        publish_state();
        return;
    }
    if (service=="/arm_sim/pause") {
        bool valid=args.is_object();
        std::string error=valid?"":"args must be an object";
        if (valid) if (const auto* data=args.find("data")) {
            if (!data->is_bool()) { valid=false; error="data must be boolean"; }
            else {
                const bool was_paused=paused_;
                paused_=data->boolean();
                if (was_paused && !paused_) reset_schedule(Clock::now());
                // 恢复时重设下一步调度，避免把暂停期间的墙钟时间当成待补物理步。
            }
        }
        respond(message,service,Json::Object{{"data",paused_}},valid,error);
        return;
    }
    if (service=="/arm_sim/set_integrator") {
        bool valid=args.is_object();
        std::string errors=valid?"":"args must be an object";
        if (valid) {
            if (const auto* method=args.find("method")) {
                try {
                    if (!method->is_string()) throw std::invalid_argument("must be a string");
                    auto parsed=parse_integrator(method->string());
                    integrator_=parsed;
                    integrator_name_=method->string();
                } catch (const std::exception& e) {
                    valid=false; errors="method: "+std::string(e.what());
                }
            }
            if (const auto* timestep=args.find("timestep")) {
                try {
                    if (!timestep->is_number()) throw std::invalid_argument("must be a positive finite number");
                    const double parsed=timestep->number();
                    if (parsed<=0) throw std::invalid_argument("must be a positive finite number");
                    timestep_=parsed;
                    reset_schedule(Clock::now());
                } catch (const std::exception& e) {
                    valid=false;
                    if (!errors.empty()) errors+="; ";
                    errors+="timestep: "+std::string(e.what());
                }
            }
        }
        respond(message,service,Json::Object{{"method",integrator_name_},
            {"timestep",Json::number(timestep_)}},valid,errors);
        return;
    }
    if (service=="/pid_controller/enable") {
        bool valid=args.is_object();
        std::string error=valid?"":"args must be an object";
        if (valid) if (const auto* data=args.find("data")) {
            if (!data->is_bool()) { valid=false; error="data must be boolean"; }
            else {
                pid_.set_enabled(data->boolean());
                if (!pid_.enabled()) effort_.assign(effort_.size(),0);
            }
        }
        respond(message,service,Json::Object{{"data",pid_.enabled()}},valid,error);
        return;
    }
    if (service=="/pid_controller/set_gains") {
        bool valid=args.is_object();
        std::string errors=valid?"":"args must be an object";
        if (valid) for (const auto* field:{"kp","ki","kd"}) {
            // 字段独立应用；某组增益非法不能阻止其他合法组更新。
            const auto* value=args.find(field);
            if (!value) continue;
            try {
                auto parsed=numeric_array(*value,state_.q.size(),field,true);
                if (std::string(field)=="kp") pid_.set_kp(parsed);
                else if (std::string(field)=="ki") pid_.set_ki(parsed);
                else pid_.set_kd(parsed);
            } catch (const std::exception& e) {
                valid=false;
                if (!errors.empty()) errors+="; ";
                errors+=std::string(field)+": "+e.what();
            }
        }
        respond(message,service,Json::Object{{"kp",numbers(pid_.kp())},
            {"ki",numbers(pid_.ki())},{"kd",numbers(pid_.kd())}},valid,errors);
        return;
    }
}

void ArmSimulation::publish_state() {
    Json::Array names;
    for (std::size_t i=0;i<state_.q.size();++i) names.push_back("joint"+std::to_string(i+1));
    const double maximum_seconds=static_cast<double>(std::numeric_limits<std::int64_t>::max());
    const double stamp_time=std::min(simulation_time_,maximum_seconds);
    auto seconds=static_cast<std::int64_t>(std::floor(stamp_time));
    auto nanoseconds=static_cast<std::int64_t>(std::llround((stamp_time-seconds)*1e9));
    if (nanoseconds==1000000000) { ++seconds; nanoseconds=0; }
    // 四舍五入可能让纳秒达到 1e9，必须进位以保持规范时间戳。
    router_.receive(endpoint_,Json::Object{{"op","publish"},{"topic","/joint_states"},
        {"msg",Json::Object{{"header",Json::Object{{"stamp",Json::Object{
            {"sec",Json::number(static_cast<double>(seconds))},
            {"nanosec",Json::number(static_cast<double>(nanoseconds))}}},{"frame_id",""}}},
            {"name",std::move(names)},{"position",numbers(state_.q)},
            {"velocity",numbers(state_.v)},{"effort",numbers(effort_)}}}});
}

bool ArmSimulation::tick() {
    const auto now=Clock::now();
    std::size_t budget=64;
    // paused/halted 都停止物理与 PID 推进；下方状态发布仍继续运行。
    while (!paused_ && !halted_ && budget-- && now>=next_step_) {
        try {
            effort_=pid_.update(state_.q,state_.v,timestep_);
            // 每个物理步先更新一次 PID，力矩在该步积分器的所有子阶段保持不变。
            const auto acceleration=[this](double,const Vector& q,const Vector& velocity) {
                return ArmDynamics::acceleration(q,velocity,effort_,parameters_.masses(),
                                                 parameters_.lengths(),parameters_.gravity());
            };
            auto candidate=step(integrator_,simulation_time_,timestep_,state_,acceleration);
            // 候选状态通过有限值检查后才提交；非有限状态触发停步，服务仍可响应。
            const double candidate_time=simulation_time_+timestep_;
            for (double value:candidate.q) if (!std::isfinite(value)) throw std::runtime_error("nonfinite position");
            for (double value:candidate.v) if (!std::isfinite(value)) throw std::runtime_error("nonfinite velocity");
            if (!std::isfinite(candidate_time)) throw std::runtime_error("nonfinite simulation time");
            state_=std::move(candidate);
            simulation_time_=candidate_time;
            for (const auto& hook:step_hooks_) hook();
            next_step_+=duration(timestep_);
        } catch (const std::exception&) {
            halted_=true; // /arm_sim/reset 清除停步状态，是明确的恢复入口。
        }
    }
    if (now>=next_publish_) {
        publish_state();
        constexpr auto interval=std::chrono::microseconds(16667);
        do next_publish_+=interval; while (next_publish_<=now);
    }
    return !paused_ && !halted_ && now>=next_step_;
}

} // namespace pendularm
