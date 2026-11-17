// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "transforms.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace project3 {
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
Matrix4 identity_matrix() {
    // 中文导读：齐次矩阵的左上角是旋转，最后一列是平移；单位矩阵代表不动。
    return {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_two_link_planar_arm_matches_hand_calculated_tip
// TEST-MAP: 手算末端位置检查 parent × local 顺序及矩阵布局。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
Matrix4 pose_matrix(const Vector3& xyz, const Quaternion& q) {
    // 输入 q 为单位四元数，分量顺序是 x,y,z,w；返回数组按列存储。
    // 考点：公式中的正负号或行列一旦写反，单测应使用非零旋转检测。
    const auto [x,y,z,w]=q;
    return {1-2*(y*y+z*z), 2*(x*y+z*w), 2*(x*z-y*w), 0,
            2*(x*y-z*w), 1-2*(x*x+z*z), 2*(y*z+x*w), 0,
            2*(x*z+y*w), 2*(y*z-x*w), 1-2*(x*x+y*y), 0,
            xyz[0],xyz[1],xyz[2],1};
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_two_link_planar_arm_matches_hand_calculated_tip
// TEST-MAP: 手算末端位置检查 parent × local 顺序及矩阵布局。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
Matrix4 multiply(const Matrix4& parent, const Matrix4& local) {
    // result[r,c] = sum(parent[r,k] * local[k,c])；列优先下索引为 4*c+r。
    // 世界变换必须是 parent * local。只测单位阵或纯平移无法有效区分顺序。
    Matrix4 result{};
    for (std::size_t c=0;c<4;++c)
        for (std::size_t r=0;r<4;++r)
            for (std::size_t k=0;k<4;++k)
                result[4*c+r]+=parent[4*k+r]*local[4*c+k];
    return result;
}
// TEST-MAP: tests/test_fk.py -> test_support/test_phase3.py::Phase3Tests.test_rotations_branching_and_generic_names
// TEST-MAP: RPY 顺序、分支与任意命名的零配置 FK。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_each_rpy_axis_and_pi_rotations_remain_finite
// TEST-MAP: 各旋转轴在正负 pi 和接近 pi 时仍正确且有限。
Quaternion quaternion_from_rpy(const Vector3& rpy) {
    // URDF 的角度单位是弧度，RPY 对应 Rz(yaw)*Ry(pitch)*Rx(roll)。
    // 四元数使用半角；测试应让三个角都非零，才能区分旋转顺序。
    const double sr=std::sin(rpy[0]/2), cr=std::cos(rpy[0]/2);
    const double sp=std::sin(rpy[1]/2), cp=std::cos(rpy[1]/2);
    const double sy=std::sin(rpy[2]/2), cy=std::cos(rpy[2]/2);
    // Hamilton product qz(yaw) * qy(pitch) * qx(roll).
    Quaternion q{sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                 cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy};
    const double norm=std::hypot(std::hypot(q[0],q[1]),std::hypot(q[2],q[3]));
    for (auto& component:q) component/=norm;
    return q;
}

namespace {
// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp
// TEST-MAP: origin 在 motion 前；旋转轴归一化，平移轴不归一化；额外检查不截断位置。
Quaternion rotation_product(const Quaternion& a,const Quaternion& b) {
    // Hamilton 乘积 a*b：对列向量相当于先施加 b，再施加 a；旋转通常不可交换。
    // 归一化抑制浮点误差；q 和 -q 表示相同旋转，测试不要直接比较符号。
    const auto [x,y,z,w]=a;
    const auto [u,v,t,s]=b;
    Quaternion q{w*u+x*s+y*t-z*v, w*v-x*t+y*s+z*u,
                 w*t+x*v-y*u+z*s, w*s-x*u-y*v-z*t};
    const double norm=std::hypot(std::hypot(q[0],q[1]),std::hypot(q[2],q[3]));
    for (auto& value:q) value/=norm;
    return q;
}
// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp
// TEST-MAP: origin 在 motion 前；旋转轴归一化，平移轴不归一化；额外检查不截断位置。
// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_scaled_rotation_axes
// TEST-MAP: 极小/极大旋转轴归一化不能下溢或上溢。
Quaternion axis_rotation(Vector3 axis,double angle) {
    // 轴角公式 q=(单位轴*sin(angle/2), cos(angle/2))，不能用完整角度代替半角。
    // 先除最大绝对分量再求模，避免 1e200 的平方溢出或 1e-200 的平方下溢。
    // Scale before normalizing to handle tiny or very large finite axes.
    const double scale=std::max({std::abs(axis[0]),std::abs(axis[1]),std::abs(axis[2])});
    if (scale==0 || !std::isfinite(scale)) throw std::runtime_error("invalid rotation axis");
    for (auto& value:axis) value/=scale;
    const double norm=std::hypot(axis[0],axis[1],axis[2]);
    const double sine=std::sin(angle/2);
    return {axis[0]/norm*sine,axis[1]/norm*sine,axis[2]/norm*sine,std::cos(angle/2)};
}
}

// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_mixed_motion_nonunit_axes_rotated_origins_no_clamp
// TEST-MAP: origin 在 motion 前；旋转轴归一化，平移轴不归一化；额外检查不截断位置。
// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_replacement_ignored_names_empty_and_repeated_messages
// TEST-MAP: 完整替换状态；遗漏归零，未知/fixed 名称忽略，时间戳原样复制。
// TEST-MAP: tests/test_fk.py -> test_support/test_phase3.py::Phase3Tests.test_camera_complete_periodic_and_late_subscription
// TEST-MAP: 零配置保留 origin，fixed 与可动关节均完整发布。
pendularm::Json joint_configuration_tf(const Robot& robot,
    const std::map<std::string,double>& positions,const pendularm::Json& stamp) {
    using pendularm::Json;
    Json::Array transforms;
    transforms.reserve(robot.joints.size());
    for (const auto& joint:robot.joints) {
        // /tf 每条是局部 parent->child，不在这里沿树累计；fixed 关节也必须输出。
        auto xyz=joint.origin.xyz;
        auto q=quaternion_from_rpy(joint.origin.rpy);
        const auto found=positions.find(joint.name);
        const double position=found==positions.end()?0:found->second;
        // 未命名的可动关节归零。FK 按给定 q 计算，不在这里按 limit 截断。
        if (!std::isfinite(position)) throw std::runtime_error("non-finite joint position");
        if (joint.type=="revolute" || joint.type=="continuous") {
            q=rotation_product(q,axis_rotation(joint.axis,position));
        } else if (joint.type=="prismatic") {
            // T_origin*T_motion 的平移为 origin.xyz + R_origin*(axis*q)。
            // 本课程平移轴保留长度：axis=(2,0,0), q=.3 时位移长度为 .6。
            // 若 origin 绕 Z 转 90 度，该位移沿父坐标系 +Y，而不是 +X。
            // T_origin * Trans(q*axis): rotate the unnormalized displacement
            // by the origin rotation, then add its translation.
            const auto rotation=pose_matrix({0,0,0},q);
            for (std::size_t r=0;r<3;++r)
                for (std::size_t c=0;c<3;++c)
                    xyz[r]+=rotation[4*c+r]*joint.axis[c]*position;
        }
        for (double value:xyz)
            if (!std::isfinite(value)) throw std::runtime_error("non-finite joint translation");
        transforms.push_back(Json::Object{
            {"header",Json::Object{
                {"stamp",stamp},
                {"frame_id",robot.links[joint.parent]}}},
            {"child_frame_id",robot.links[joint.child]},
            {"transform",Json::Object{
                {"translation",Json::Object{{"x",Json::number(xyz[0])},
                    {"y",Json::number(xyz[1])},{"z",Json::number(xyz[2])}}},
                {"rotation",Json::Object{{"x",Json::number(q[0])},{"y",Json::number(q[1])},
                    {"z",Json::number(q[2])},{"w",Json::number(q[3])}}}}}});
    }
    return Json::Object{{"transforms",std::move(transforms)}};
}

// TEST-MAP: tests/test_fk.py -> test_support/test_phase3.py::Phase3Tests.test_camera_complete_periodic_and_late_subscription
// TEST-MAP: 零配置保留 origin，fixed 与可动关节均完整发布。
pendularm::Json zero_configuration_tf(const Robot& robot) {
    // 零配置仅令运动量为零，URDF origin 的固定平移和旋转仍然存在。
    using pendularm::Json;
    return joint_configuration_tf(robot,{},Json::Object{
        {"sec",Json::number(0)},{"nanosec",Json::number(0)}});
}
}
