#include "ik_trial.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace pendularm {
// Trial 通过服务和 action 的反馈/结果编排试验，不直接控制关节或读取 joint_states。
// 本实现的试验 duration 用 steady_clock 墙钟；action 的 hold 用仿真时间。
namespace {

double setting(const Json& args,const char* name,double current,bool positive) {
    const auto* value=args.find(name);
    if (!value) return current;
    if (!value->is_number()) throw std::invalid_argument(std::string(name)+" must be numeric");
    const double parsed=value->number();
    if (!std::isfinite(parsed) || (positive?parsed<=0:parsed<0))
        throw std::invalid_argument(std::string(name)+(positive?
            " must be positive and finite":" must be nonnegative and finite"));
    return parsed;
}

bool successful(const Json& response) {
    const auto* result=response.find("result");
    return result && result->is_bool() && result->boolean();
}

} // namespace

IKTrial::IKTrial(Router& router,ArmSimulation& simulation)
    : router_(router),simulation_(simulation) {
    endpoint_=router_.connect([this](const Json& message){receive(message);});
    for (const auto& registration:std::vector<std::pair<const char*,const char*>>{
             {"/ik_trial/start","ik_trial/Start"},
             {"/ik_trial/skip","std_srvs/Trigger"},
             {"/ik_trial/stop","std_srvs/Trigger"}})
        router_.receive(endpoint_,Json::Object{{"op","advertise_service"},
            {"service",registration.first},{"type",registration.second}});
    router_.receive(endpoint_,Json::Object{{"op","subscribe"},
        {"topic","/ik_action/feedback"},{"type","ik_action/Feedback"}});
    router_.receive(endpoint_,Json::Object{{"op","subscribe"},
        {"topic","/ik_action/result"},{"type","ik_action/Result"}});
    router_.receive(endpoint_,Json::Object{{"op","advertise"},
        {"topic","/ik_trial/status"},{"type","ik_trial/Status"}});
    simulation_.add_reset_hook([this]{on_reset();});
}

IKTrial::~IKTrial() { router_.disconnect(endpoint_); }

void IKTrial::respond(const Json& request,const std::string& service,Json values,
                      bool result,const std::string& status) {
    router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service",service},
        {"id",request.at("id")},{"values",std::move(values)},
        {"result",result},{"status",status}});
}

Json IKTrial::call_service(const std::string& service,Json args) {
    // 当前本地服务经 Router 同步回调；用调用 ID 捕获本次响应，不假设 TCP 同步。
    const std::string id="trial-call-"+std::to_string(next_call_++);
    awaiting_id_=id;
    internal_response_.reset();
    router_.receive(endpoint_,Json::Object{{"op","call_service"},{"service",service},
        {"id",id},{"args",std::move(args)}});
    if (!internal_response_) {
        awaiting_id_.reset();
        return Json::Object{{"result",false},{"status","internal service did not respond"},
                            {"values",Json::Object{}}};
    }
    Json result=std::move(*internal_response_);
    internal_response_.reset();
    awaiting_id_.reset();
    return result;
}

double IKTrial::current_elapsed(Clock::time_point now) const {
    if (!running_) return elapsed_;
    return std::chrono::duration<double>(now-started_).count();
}

Json IKTrial::settings() const {
    return Json::Object{{"duration",Json::number(duration_)},
        {"epsilon",Json::number(epsilon_)},{"success_hold",Json::number(success_hold_)}};
}

void IKTrial::clear_flight() {
    // 停止或超时后清空全部在途信息，避免 status 展示无人追踪的旧误差/目标。
    goal_id_.reset();
    target_.reset();
    error_.reset();
    desired_positions_.reset();
    expected_joint_count_=0;
    action_status_="idle";
}

void IKTrial::stop_internal(bool cancel,bool publish) {
    if (running_) elapsed_=current_elapsed();
    running_=false;
    // 取消前先置为停止，之后收到 preempted 不会被误当作继续采样的理由。
    if (cancel && goal_id_)
        (void)call_service("/ik_action/cancel_goal",Json::Object{{"goal_id",*goal_id_}});
    clear_flight();
    if (publish) publish_status();
}

bool IKTrial::submit_target() {
    const auto parameter_response=call_service("/arm_sim/set_params",Json::Object{});
    if (!successful(parameter_response)) return false;
    const auto* values=parameter_response.find("values");
    const auto* lengths_json=values && values->is_object()?values->find("lengths"):nullptr;
    if (!lengths_json || !lengths_json->is_array()) return false;
    Vector lengths;
    try {
        for (const auto& item:lengths_json->array()) {
            if (!item.is_number()) return false;
            const double length=item.number();
            if (!std::isfinite(length) || length<=0) return false;
            lengths.push_back(length);
        }
    } catch (const std::exception&) { return false; }
    if (lengths.size()!=2 && lengths.size()!=3) return false;

    std::uniform_real_distribution<double> angle(-std::acos(-1.0),std::acos(-1.0));
    // 随机采关节角再做 FK，天然构造可达目标；三连杆同时传对应的末端朝向。
    for (int attempt=0;attempt<16;++attempt) {
        Vector positions(lengths.size());
        for (double& value:positions) value=angle(random_);
        const auto pose=Kinematics::forward(positions,lengths);
        IKTarget candidate{pose.x,pose.y,std::nullopt};
        Json::Object args{{"x",Json::number(pose.x)},{"y",Json::number(pose.y)},
                          {"epsilon",Json::number(epsilon_)},
                          {"success_hold",Json::number(success_hold_)}};
        if (positions.size()==3) {
            candidate.phi=pose.phi;
            args["phi"]=Json::number(pose.phi);
        }
        auto response=call_service("/ik_action/send_goal",std::move(args));
        if (!successful(response)) continue;
        const auto* values=response.find("values");
        const auto* id=values && values->is_object()?values->find("goal_id"):nullptr;
        if (!id || !id->is_string()) continue;
        goal_id_=id->string();
        target_=candidate;
        expected_joint_count_=positions.size();
        error_.reset();
        desired_positions_.reset();
        action_status_="active";
        return true;
    }
    return false;
}

void IKTrial::handle_feedback(const Json& payload) {
    if (!running_ || !goal_id_ || !payload.is_object()) return;
    const auto* id=payload.find("goal_id");
    if (!id || !id->is_string() || id->string()!=*goal_id_) return;
    // 只接受当前 goal_id 的反馈，旧目标迟到的消息不能污染当前状态。
    const auto* distance=payload.find("distance_remaining");
    const auto* positions=payload.find("positions");
    if (!distance || !distance->is_number() || !positions || !positions->is_array()) return;
    try {
        const double parsed=distance->number();
        if (!std::isfinite(parsed) || parsed<0) return;
        Vector desired;
        for (const auto& item:positions->array()) {
            if (!item.is_number()) return;
            const double value=item.number();
            if (!std::isfinite(value)) return;
            desired.push_back(value);
        }
        if (desired.size()!=expected_joint_count_) return;
        error_=parsed;
        desired_positions_=std::move(desired);
        action_status_="active";
    } catch (const std::exception&) {}
}

void IKTrial::handle_result(const Json& payload) {
    if (!running_ || !goal_id_ || !payload.is_object()) return;
    const auto* id=payload.find("goal_id");
    const auto* outcome=payload.find("outcome");
    if (!id || !id->is_string() || id->string()!=*goal_id_ ||
        !outcome || !outcome->is_string()) return;
    const std::string concluded=outcome->string();
    if (concluded!="reached" && concluded!="preempted") return;
    if (const auto* final_distance=payload.find("final_distance")) {
        try {
            if (final_distance->is_number()) error_=final_distance->number();
        } catch (const std::exception&) {}
    }
    action_status_=concluded;
    if (concluded=="reached") ++targets_reached_;
    // preempted（取消/跳过）不能算成功；只有 reached 增加计数。
    publish_status();
    goal_id_.reset();
    if (current_elapsed()>=duration_) { stop_internal(false,true); return; }
    if (!submit_target()) stop_internal(false,true);
}

void IKTrial::publish_status() {
    Json target=target_?target_json(*target_):Json();
    Json error=error_?Json::number(*error_):Json();
    Json desired=desired_positions_?vector_json(*desired_positions_):Json();
    router_.receive(endpoint_,Json::Object{{"op","publish"},{"topic","/ik_trial/status"},
        {"msg",Json::Object{{"running",running_},{"elapsed",Json::number(current_elapsed())},
            {"duration",Json::number(duration_)},
            {"targets_reached",Json::number(static_cast<double>(targets_reached_))},
            {"target",std::move(target)},{"error",std::move(error)},
            {"desired_positions",std::move(desired)},{"action_status",action_status_}}}});
}

void IKTrial::receive(const Json& message) {
    if (!message.is_object()) return;
    const auto* operation=message.find("op");
    if (!operation || !operation->is_string()) return;
    if (operation->string()=="service_response") {
        const auto* id=message.find("id");
        if (awaiting_id_ && id && id->is_string() && id->string()==*awaiting_id_)
            internal_response_=message;
        return;
    }
    if (operation->string()=="publish") {
        const auto* topic=message.find("topic");
        const auto* payload=message.find("msg");
        if (!topic || !topic->is_string() || !payload) return;
        if (topic->string()=="/ik_action/feedback") handle_feedback(*payload);
        else if (topic->string()=="/ik_action/result") handle_result(*payload);
        return;
    }
    if (operation->string()!="call_service") return;
    const auto service=message.at("service").string();
    const auto& args=message.at("args");
    if (service=="/ik_trial/start") {
        if (!args.is_object()) {
            respond(message,service,settings(),false,"args must be an object");
            return;
        }
        std::string errors;
        try { duration_=setting(args,"duration",duration_,true); }
        catch (const std::exception& error) { errors=error.what(); }
        try { epsilon_=setting(args,"epsilon",epsilon_,true); }
        catch (const std::exception& error) { if (!errors.empty()) errors+="; "; errors+=error.what(); }
        try { success_hold_=setting(args,"success_hold",success_hold_,false); }
        catch (const std::exception& error) { if (!errors.empty()) errors+="; "; errors+=error.what(); }
        if (!errors.empty()) { respond(message,service,settings(),false,errors); return; }

        (void)call_service("/ik_action/cancel_goal",Json::Object{});
        // 每次 start 都重新开始：取消旧动作，清计数、清时钟并立即提交首个目标。
        running_=true;
        targets_reached_=0;
        elapsed_=0;
        started_=Clock::now();
        next_status_=started_;
        clear_flight();
        if (!submit_target()) {
            stop_internal(false,true);
            respond(message,service,settings(),false,"could not submit a reachable action target");
            return;
        }
        publish_status();
        respond(message,service,settings(),true);
        return;
    }
    if (service=="/ik_trial/skip") {
        if (!args.is_object()) { respond(message,service,Json::Object{},false,"args must be an object"); return; }
        if (!running_) { respond(message,service,Json::Object{},false,"no trial is running"); return; }
        if (goal_id_)
            (void)call_service("/ik_action/cancel_goal",Json::Object{{"goal_id",*goal_id_}});
        goal_id_.reset();
        if (!submit_target()) {
            stop_internal(false,true);
            respond(message,service,Json::Object{},false,"could not submit a replacement target");
            return;
        }
        publish_status();
        respond(message,service,Json::Object{{"goal_id",*goal_id_}},true);
        return;
    }
    if (service=="/ik_trial/stop") {
        if (!args.is_object()) { respond(message,service,Json::Object{},false,"args must be an object"); return; }
        if (!running_) { respond(message,service,Json::Object{},false,"no trial is running"); return; }
        stop_internal(true,true);
        respond(message,service,Json::Object{},true);
    }
}

void IKTrial::tick() {
    if (!running_) return;
    const auto now=Clock::now();
    if (current_elapsed(now)>=duration_) { stop_internal(true,true); return; }
    if (now>=next_status_) {
        publish_status();
        next_status_=now+std::chrono::milliseconds(100);
    }
}

void IKTrial::on_reset() {
    if (running_) stop_internal(true,true);
}

} // namespace pendularm
