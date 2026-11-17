// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "robot_world_state_publisher.hpp"
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
namespace project3 {
using pendularm::Json;
namespace {
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
Vector3 xyz(const Json& value) {
    return {value.at("x").number(),value.at("y").number(),value.at("z").number()};
}
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_each_rpy_axis_and_pi_rotations_remain_finite
// TEST-MAP: 各旋转轴在正负 pi 和接近 pi 时仍正确且有限。
Matrix4 pose(const Json& translation,const Json& rotation) {
    Quaternion q{rotation.at("x").number(),rotation.at("y").number(),
                 rotation.at("z").number(),rotation.at("w").number()};
    const auto norm=std::hypot(std::hypot(q[0],q[1]),std::hypot(q[2],q[3]));
    if (!std::isfinite(norm) || norm==0) throw std::runtime_error("invalid quaternion");
    for (auto& value:q) value/=norm;
    return pose_matrix(xyz(translation),q);
}
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
RobotWorldStatePublisher::RobotWorldStatePublisher(pendularm::Router& router):router_(router) {
    endpoint_=router_.connect([this](const Json& message) { receive(message); });
    for (const auto* topic:{"/tf","/global_pose"})
        router_.receive(endpoint_,Json::Object{{"op","subscribe"},{"topic",topic},
            {"type",std::string(topic)=="/tf"?"tf/tfMessage":"geometry_msgs/Pose"}});
    router_.receive(endpoint_,Json::Object{{"op","advertise"},{"topic","/xform_world"},
        {"type","xform_world/MatrixTransformArray"}});
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
RobotWorldStatePublisher::~RobotWorldStatePublisher() { router_.disconnect(endpoint_); }
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_two_link_planar_arm_matches_hand_calculated_tip
// TEST-MAP: 手算末端位置检查 parent × local 顺序及矩阵布局。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_large_actual_tree_and_successive_replacements
// TEST-MAP: 1000 关节完整遍历；反复替换无旧节点残留。
Json RobotWorldStatePublisher::compose(const std::vector<Edge>& edges,const Json& stamp,
                                       const Matrix4& global) const {
    // 输入是最近一整帧局部 TF，输出每个 link 的世界矩阵；输出包括根，局部 TF 不包括根。
    Json::Array transforms;
    if (edges.empty()) return Json::Object{{"transforms",std::move(transforms)}};
    std::set<std::string> links,children;
    std::map<std::string,std::vector<std::size_t>> outgoing;
    for (std::size_t i=0;i<edges.size();++i) {
        const auto& edge=edges[i];
        links.insert(edge.parent); links.insert(edge.child);
        if (!children.insert(edge.child).second) throw std::runtime_error("multiple parents");
        outgoing[edge.parent].push_back(i);
    }
    std::string root; std::size_t roots=0;
    // 根出现在 parent 集合而不在 child 集合；不能靠消息顺序猜根。
    for (const auto& link:links) if (!children.count(link)) { root=link; ++roots; }
    if (roots!=1) throw std::runtime_error("tf needs one root");
    std::vector<std::pair<std::string,Matrix4>> pending{{root,global}};
    // 根从 global_pose 开始而不是总从单位阵开始，后代都会继承全局旋转和平移。
    std::set<std::string> seen;
    while (!pending.empty()) {
        auto [link,world]=std::move(pending.back()); pending.pop_back();
        if (!seen.insert(link).second) throw std::runtime_error("cycle in tf");
        Json::Array matrix;
        for (double value:world) {
            if (!std::isfinite(value)) throw std::runtime_error("non-finite world transform");
            matrix.push_back(Json::number(value));
        }
        transforms.push_back(Json::Object{{"header",Json::Object{{"stamp",stamp},{"frame_id","global_frame"}}},
            {"child_frame_id",link},{"matrix",std::move(matrix)}});
        for (auto index:outgoing[link]) {
            const auto& edge=edges[index];
            pending.emplace_back(edge.child,multiply(world,edge.local));
            // child_world = parent_world * parent_to_child；兄弟节点各用自己的父变换。
        }
    }
    if (seen.size()!=links.size()) throw std::runtime_error("disconnected tf");
    return Json::Object{{"transforms",std::move(transforms)}};
}
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_reload_replaces_both_topics_and_preserves_pose
// TEST-MAP: 换模型清除旧节点，保留全局位姿。
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_00_pose_before_first_robot_and_latest_pose
// TEST-MAP: 全局位姿作用于所有 link；局部 TF 不受影响；矩阵按列优先输出。
void RobotWorldStatePublisher::receive(const Json& message) {
    if (message.at("op").string()!="publish") return;
    try {
        const auto& payload=message.at("msg");
        if (message.at("topic").string()=="/tf") {
            // 每次从空 candidate 建新边集；不能把新 TF 合并到旧树中，否则换模型后残留旧 link。
            std::vector<Edge> candidate;
            Json stamp=Json::Object{{"sec",Json::number(0)},{"nanosec",Json::number(0)}};
            const auto& entries=payload.at("transforms").array();
            if (!entries.empty()) stamp=entries.front().at("header").at("stamp");
            for (const auto& entry:entries) {
                const auto& transform=entry.at("transform");
                candidate.push_back({entry.at("header").at("frame_id").string(),
                    entry.at("child_frame_id").string(),pose(transform.at("translation"),transform.at("rotation"))});
            }
            auto composed=compose(candidate,stamp,global_);
            edges_=std::move(candidate); stamp_=std::move(stamp); message_=std::move(composed);
            if (!received_tf_) next_publish_={};
            received_tf_=true;
        } else if (message.at("topic").string()=="/global_pose") {
            // 全局位姿独立保存，可先于机器人到达，且跨模型重载保留。
            // 改变 pose 只重算世界矩阵，不改局部 TF，也不改源 joint_state 的时间戳。
            auto candidate=pose(payload.at("position"),payload.at("orientation"));
            if (received_tf_) message_=compose(edges_,stamp_,candidate);
            global_=candidate;
        }
    } catch (const std::exception&) {
        // Invalid external topic payloads must not interrupt the runtime.
    }
}
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_periodic_current_complete_topics_without_new_inputs
// TEST-MAP: 无新输入仍周期发布；晚订阅第一帧完整且及时。
void RobotWorldStatePublisher::tick() {
    const auto now=pendularm::Router::Clock::now();
    if (!received_tf_ || now<next_publish_) return;
    next_publish_=now+std::chrono::milliseconds(100);
    router_.receive(endpoint_,Json::Object{{"op","publish"},{"topic","/xform_world"},{"msg",message_}});
}
}
