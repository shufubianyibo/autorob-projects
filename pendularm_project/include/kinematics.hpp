#pragma once

#include "arm_dynamics.hpp"
#include "arm_params.hpp"
#include "middleware.hpp"

#include <optional>

namespace pendularm {

struct Pose2D {
    // 末端世界位置 (x,y) 与世界朝向 phi，长度单位 m，角度单位 rad。
    double x=0;
    double y=0;
    double phi=0;
};

struct IKTarget {
    double x=0;
    double y=0;
    std::optional<double> phi;
};

struct IKSolution {
    IKTarget target;
    Vector positions;
};

class Kinematics {
    // FK 用相对关节角的累积角；IK 返回任意有效肘部支路，不要求唯一解。
public:
    static Pose2D forward(const Vector& positions,const Vector& lengths);
    static Vector solve(const IKTarget& target,const Vector& lengths);
};

class IKNode {
public:
    IKNode(Router& router,ArmParameters& parameters);
    ~IKNode();
    IKNode(const IKNode&)=delete;
    IKNode& operator=(const IKNode&)=delete;

    // 解析服务/动作请求，每次使用当前实时连杆长度求解。
    IKSolution solve_request(const Json& args) const;

private:
    Router& router_;
    ArmParameters& parameters_;
    Router::Endpoint endpoint_;

    void receive(const Json& message);
};

Json target_json(const IKTarget& target);
Json vector_json(const Vector& values);

} // namespace pendularm
