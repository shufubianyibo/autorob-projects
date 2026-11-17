#include "ik_action.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace pendularm {
// 单目标动作状态机：无目标→active→reached/preempted，每个目标仅发布一次结果。
namespace {

double optional_number(const Json& args,const char* name,double fallback,
                       bool strictly_positive) {
    const auto* value=args.find(name);
    if (!value) return fallback;
    if (!value->is_number()) throw std::invalid_argument(std::string(name)+" must be numeric");
    const double parsed=value->number();
    if (!std::isfinite(parsed) || (strictly_positive?parsed<=0:parsed<0))
        throw std::invalid_argument(std::string(name)+(strictly_positive?
            " must be positive and finite":" must be nonnegative and finite"));
    return parsed;
}

} // namespace

DwellTracker::DwellTracker(double epsilon,double hold) : epsilon_(epsilon),hold_(hold) {
    if (!std::isfinite(epsilon_) || epsilon_<=0 || !std::isfinite(hold_) || hold_<0)
        throw std::invalid_argument("invalid action dwell settings");
}

bool DwellTracker::update(double simulation_time,double distance) {
    // 必须连续留在 epsilon 球内达 hold 秒；任何越界清空起始时刻。
    // 使用仿真时间，暂停不会累计停留时长；hold=0 在首次进入时立即成功。
    if (!std::isfinite(simulation_time) || !std::isfinite(distance) || distance<0)
        throw std::invalid_argument("invalid action dwell sample");
    if (distance>epsilon_) { inside_since_.reset(); return false; }
    if (!inside_since_) inside_since_=simulation_time;
    return hold_==0 || simulation_time-*inside_since_>=hold_;
}

void DwellTracker::reset() { inside_since_.reset(); }

IKAction::IKAction(Router& router,const ArmParameters& parameters,const IKNode& ik,
                   ArmSimulation& simulation)
    : router_(router),parameters_(parameters),ik_(ik),simulation_(simulation) {
    endpoint_=router_.connect([this](const Json& message){receive(message);});
    for (const auto& registration:std::vector<std::pair<const char*,const char*>>{
             {"/ik_action/send_goal","ik_action/SendGoal"},
             {"/ik_action/cancel_goal","ik_action/CancelGoal"}})
        router_.receive(endpoint_,Json::Object{{"op","advertise_service"},
            {"service",registration.first},{"type",registration.second}});
    router_.receive(endpoint_,Json::Object{{"op","advertise"},
        {"topic","/ik_action/feedback"},{"type","ik_action/Feedback"}});
    router_.receive(endpoint_,Json::Object{{"op","advertise"},
        {"topic","/ik_action/result"},{"type","ik_action/Result"}});
    simulation_.add_reset_hook([this]{on_reset();});
    simulation_.add_step_hook([this]{tick();});
}

IKAction::~IKAction() { router_.disconnect(endpoint_); }

void IKAction::respond(const Json& request,const std::string& service,Json values,
                       bool result,const std::string& status) {
    router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service",service},
        {"id",request.at("id")},{"values",std::move(values)},
        {"result",result},{"status",status}});
}

void IKAction::publish(const std::string& topic,Json payload) {
    router_.receive(endpoint_,Json::Object{{"op","publish"},{"topic",topic},
                                           {"msg",std::move(payload)}});
}

double IKAction::distance(const Goal& goal) const {
    const auto pose=Kinematics::forward(simulation_.state().q,parameters_.lengths());
    return std::hypot(goal.target.x-pose.x,goal.target.y-pose.y);
}

void IKAction::publish_command(const Goal& goal) {
    Json::Array names;
    for (std::size_t i=0;i<goal.positions.size();++i)
        names.push_back("joint"+std::to_string(i+1));
    publish("/joint_trajectory",Json::Object{
        {"header",Json::Object{{"stamp",Json::Object{{"sec",Json::number(0)},
            {"nanosec",Json::number(0)}}},{"frame_id",""}}},
        {"joint_names",std::move(names)},
        {"points",Json::Array{Json::Object{{"positions",vector_json(goal.positions)},
            {"velocities",vector_json(Vector(goal.positions.size(),0))},
            {"accelerations",Json::Array{}},{"time_from_start",Json::Object{
                {"sec",Json::number(0)},{"nanosec",Json::number(0)}}}}}}});
}

void IKAction::finish(const std::string& outcome,double final_distance) {
    if (!active_) return;
    Goal completed=*active_;
    // 先清 active，再发布终态，防止后续 tick 对同一目标重复发布结果。
    active_.reset();
    publish("/ik_action/result",Json::Object{{"goal_id",completed.id},
        {"outcome",outcome},{"target",target_json(completed.target)},
        {"final_distance",Json::number(final_distance)}});
}

void IKAction::receive(const Json& message) {
    if (!message.is_object()) return;
    const auto* operation=message.find("op");
    if (!operation || !operation->is_string() || operation->string()!="call_service") return;
    const auto service=message.at("service").string();
    const auto& args=message.at("args");
    if (service=="/ik_action/send_goal") {
        try {
            if (!args.is_object()) throw std::invalid_argument("args must be an object");
            const double epsilon=optional_number(args,"epsilon",0.03,true);
            const double hold=optional_number(args,"success_hold",0.25,false);
            auto solution=ik_.solve_request(args);
            // 先完成全部验证与 IK，再抢占旧目标；不可达的新请求不影响旧目标。
            if (active_) finish("preempted",distance(*active_));
            const std::string goal_id="goal-"+std::to_string(next_goal_++);
            active_.emplace(Goal{goal_id,solution.target,std::move(solution.positions),
                                 epsilon,hold,simulation_.simulation_time(),
                                 DwellTracker(epsilon,hold)});
            last_tick_time_=std::numeric_limits<double>::quiet_NaN();
            publish_command(*active_);
            respond(message,service,Json::Object{{"goal_id",goal_id}},true);
        } catch (const std::exception& error) {
            respond(message,service,Json::Object{},false,error.what());
        }
        return;
    }
    if (service=="/ik_action/cancel_goal") {
        // 无活动目标或 ID 不匹配时必须无副作用拒绝；不能取消别人的当前目标。
        if (!args.is_object()) {
            respond(message,service,Json::Object{},false,"args must be an object");
            return;
        }
        const auto* requested=args.find("goal_id");
        if (requested && !requested->is_string()) {
            respond(message,service,Json::Object{},false,"goal_id must be a string");
            return;
        }
        if (!active_) {
            respond(message,service,Json::Object{},false,"no active goal");
            return;
        }
        if (requested && requested->string()!=active_->id) {
            respond(message,service,Json::Object{},false,"goal_id does not match active goal");
            return;
        }
        const std::string goal_id=active_->id;
        finish("preempted",distance(*active_));
        respond(message,service,Json::Object{{"goal_id",goal_id}},true);
    }
}

void IKAction::tick() {
    if (!active_) return;
    const double now=simulation_.simulation_time();
    if (now==last_tick_time_) return;
    // 主循环和物理步钩子都可能调用 tick；同一仿真时刻只处理一次。
    last_tick_time_=now;
    const double remaining=distance(*active_);
    const double elapsed=std::max(0.0,now-active_->start_time);
    publish("/ik_action/feedback",Json::Object{{"goal_id",active_->id},
        {"target",target_json(active_->target)},{"positions",vector_json(active_->positions)},
        {"distance_remaining",Json::number(remaining)},{"elapsed",Json::number(elapsed)}});
    if (active_ && active_->dwell.update(now,remaining)) finish("reached",remaining);
}

void IKAction::on_reset() {
    if (active_) finish("preempted",distance(*active_));
}

} // namespace pendularm
