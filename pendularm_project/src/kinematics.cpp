#include "kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace pendularm {
// 正运动学 FK 把关节角映射到末端位姿；闭式 IK 用余弦定理反求关节角。
namespace {

double required_number(const Json& args,const char* name) {
    const auto* value=args.find(name);
    if (!value || !value->is_number())
        throw std::invalid_argument(std::string(name)+" must be a finite number");
    const double parsed=value->number();
    if (!std::isfinite(parsed))
        throw std::invalid_argument(std::string(name)+" must be a finite number");
    return parsed;
}

Vector solve_two(double x,double y,double l1,double l2) {
    // 二连杆可达区域是闭环带：|l1-l2| <= hypot(x,y) <= l1+l2。
    const double radius=std::hypot(x,y);
    const double outer=l1+l2;
    const double inner=std::abs(l1-l2);
    const double tolerance=1e-12*std::max(1.0,outer);
    // 边界留少量浮点余量；真正不可达的点仍要拒绝，不能全部钳成边界。
    if (radius>outer+tolerance || radius<inner-tolerance)
        throw std::invalid_argument("target is outside the reachable workspace");

    if (radius<=tolerance && inner<=tolerance)
        // 等长连杆折叠到原点时解不唯一，这里选 q1=0、q2=π。
        return {0,std::acos(-1.0)};

    double cosine=(radius*radius-l1*l1-l2*l2)/(2*l1*l2);
    cosine=std::clamp(cosine,-1.0,1.0);
    // acos 的输入必须落在 [-1,1]；本实现选一个肘部支路即可。
    const double q2=std::acos(cosine);
    const double q1=std::atan2(y,x)-std::atan2(l2*std::sin(q2),l1+l2*std::cos(q2));
    // atan2 保留象限信息，用 atan(y/x) 会在 x=0 或负 x 目标处出错。
    return {q1,q2};
}

} // namespace

Json vector_json(const Vector& values) {
    Json::Array result;
    result.reserve(values.size());
    for (double value:values) result.push_back(Json::number(value));
    return result;
}

Json target_json(const IKTarget& target) {
    Json::Object result{{"x",Json::number(target.x)},{"y",Json::number(target.y)}};
    if (target.phi) result["phi"]=Json::number(*target.phi);
    return result;
}

Pose2D Kinematics::forward(const Vector& positions,const Vector& lengths) {
    if ((positions.size()!=2 && positions.size()!=3) || positions.size()!=lengths.size())
        throw std::invalid_argument("forward kinematics requires matching 2- or 3-element vectors");
    Pose2D pose;
    // 每段使用累积世界角，不是该段单独的相对关节角。
    for (std::size_t i=0;i<positions.size();++i) {
        if (!std::isfinite(positions[i]) || !std::isfinite(lengths[i]) || lengths[i]<=0)
            throw std::invalid_argument("kinematic inputs must be finite with positive lengths");
        pose.phi+=positions[i];
        pose.x+=lengths[i]*std::cos(pose.phi);
        pose.y+=lengths[i]*std::sin(pose.phi);
    }
    return pose;
}

Vector Kinematics::solve(const IKTarget& target,const Vector& lengths) {
    if (lengths.size()!=2 && lengths.size()!=3)
        throw std::invalid_argument("IK requires two or three links");
    for (double length:lengths)
        if (!std::isfinite(length) || length<=0)
            throw std::invalid_argument("IK lengths must be positive and finite");
    if (!std::isfinite(target.x) || !std::isfinite(target.y) ||
        (target.phi && !std::isfinite(*target.phi)))
        throw std::invalid_argument("IK target must be finite");

    if (lengths.size()==2) return solve_two(target.x,target.y,lengths[0],lengths[1]);

    const double phi=target.phi.value_or(0.0);
    // 三连杆先扣除末杆贡献，求腕点的二连杆 IK，再补 q3=phi-q1-q2。
    // 末端位置在总臂展内，不保证指定朝向对应的腕点也可达。
    const double wrist_x=target.x-lengths[2]*std::cos(phi);
    const double wrist_y=target.y-lengths[2]*std::sin(phi);
    auto result=solve_two(wrist_x,wrist_y,lengths[0],lengths[1]);
    result.push_back(phi-result[0]-result[1]);
    return result;
}

IKNode::IKNode(Router& router,ArmParameters& parameters)
    : router_(router),parameters_(parameters) {
    endpoint_=router_.connect([this](const Json& message){receive(message);});
    router_.receive(endpoint_,Json::Object{{"op","advertise_service"},
        {"service","/ik/solve"},{"type","ik/Solve"}});
}

IKNode::~IKNode() { router_.disconnect(endpoint_); }

IKSolution IKNode::solve_request(const Json& args) const {
    // 每次读取共享参数中的实时长度；运行时改长度后不能继续使用旧缓存。
    if (!args.is_object()) throw std::invalid_argument("args must be an object");
    IKTarget target;
    target.x=required_number(args,"x");
    target.y=required_number(args,"y");
    if (parameters_.lengths().size()==3) {
        if (const auto* phi=args.find("phi")) {
            if (!phi->is_number()) throw std::invalid_argument("phi must be a finite number");
            const double parsed=phi->number();
            if (!std::isfinite(parsed)) throw std::invalid_argument("phi must be a finite number");
            target.phi=parsed;
        }
    }
    return {target,Kinematics::solve(target,parameters_.lengths())};
}

void IKNode::receive(const Json& message) {
    if (!message.is_object()) return;
    const auto* operation=message.find("op");
    if (!operation || !operation->is_string() || operation->string()!="call_service") return;
    try {
        auto solution=solve_request(message.at("args"));
        router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service","/ik/solve"},
            {"id",message.at("id")},{"values",Json::Object{{"positions",vector_json(solution.positions)}}},
            {"result",true},{"status",""}});
    } catch (const std::exception& error) {
        router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service","/ik/solve"},
            {"id",message.at("id")},{"values",Json::Object{{"positions",Json::Array{}}}},
            {"result",false},{"status",error.what()}});
    }
}

} // namespace pendularm
