// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "robot_state_publisher.hpp"
#include "transforms.hpp"
#include <stdexcept>
namespace project3 {
using pendularm::Json;
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
RobotStatePublisher::RobotStatePublisher(pendularm::Router& router):router_(router) {
    endpoint_=router_.connect([this](const Json& message) { receive(message); });
    router_.receive(endpoint_,Json::Object{{"op","advertise"},{"topic","/tf"},{"type","tf/tfMessage"}});
    router_.receive(endpoint_,Json::Object{{"op","subscribe"},{"topic","/joint_states"},{"type","sensor_msgs/JointState"}});
}
// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
RobotStatePublisher::~RobotStatePublisher() { router_.disconnect(endpoint_); }
// TEST-MAP: tests/test_world.py -> test_support/test_phase6.py::Phase6Tests.test_periodic_current_complete_topics_without_new_inputs
// TEST-MAP: 无新输入仍周期发布；晚订阅第一帧完整且及时。
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_camera_reject_and_replace
// TEST-MAP: 接受/拒绝状态与版本对应；拒绝不覆盖旧模型。
void RobotStatePublisher::tick() {
    // 轮询参数和周期发布各有定时器；没有新输入也要持续发布完整快照，供晚订阅者使用。
    const auto now=pendularm::Router::Clock::now();
    if (now>=next_poll_) {
        next_poll_=now+std::chrono::milliseconds(100);
        router_.receive(endpoint_,Json::Object{{"op","call_service"},
            {"service","/param_server/get_param"},{"id","description"},
            {"args",Json::Object{{"name","robot_description"}}}});
    }
    if (robot_ && now>=next_publish_) {
        next_publish_=now+std::chrono::milliseconds(100);
        router_.receive(endpoint_,Json::Object{{"op","publish"},{"topic","/tf"},{"msg",tf_message_}});
    }
}
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_camera_reject_and_replace
// TEST-MAP: 接受/拒绝状态与版本对应；拒绝不覆盖旧模型。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_rejected_loads_preserve_dynamic_snapshot_then_recover
// TEST-MAP: 非法加载不破坏旧非零快照；随后合法加载可恢复。
void RobotStatePublisher::receive(const Json& message) {
    if (message.at("op").string()=="publish") {
        if (message.at("topic").string()=="/joint_states") receive_joint_state(message.at("msg"));
        return;
    }
    if (message.at("op").string()!="service_response" ||
        message.at("id").string()!="description" || !message.at("result").boolean()) return;
    const auto& values=message.at("values"); const auto& version=values.at("version");
    if (version.dump()==processed_version_.dump()) return;
    // processed_version 是最近处理过的版本，loaded_version 是最近成功加载的版本。
    // 失败版本也要记为已处理，否则每次轮询都会重复解析同一份坏 XML。
    bool accepted=false; std::string error;
    try {
        const auto& value=values.at("value");
        if (!value.is_string()) throw std::runtime_error("robot_description must be a string");
        Robot candidate=parse_robot(value.string());
        // 不仅解析要成功，初始 TF 也要构造成功，才一起替换当前模型和快照。
        Json candidate_tf=zero_configuration_tf(candidate);
        tf_message_=std::move(candidate_tf);
        robot_=std::move(candidate); loaded_version_=version; accepted=true;
        next_publish_={};
    } catch (const std::exception& failure) { error=failure.what(); }
    processed_version_=version;
    const Json status=Json::Object{{"version",version},{"accepted",accepted},
        {"error",error},{"loaded_version",loaded_version_},
        {"root_link",robot_?robot_->links[robot_->root]:""}};
    // accepted 状态必须在新模型生效之后写入；set_param 成功仅表示参数已存储。
    router_.receive(endpoint_,Json::Object{{"op","call_service"},
        {"service","/param_server/set_param"},{"id","description_status"},
        {"args",Json::Object{{"name","/robot_state_publisher/description_status"},{"value",status}}}});
}

// TEST-MAP: tests/test_fk.py -> test_support/test_phase5.py::Phase5Tests.test_replacement_ignored_names_empty_and_repeated_messages
// TEST-MAP: 完整替换状态；遗漏归零，未知/fixed 名称忽略，时间戳原样复制。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_optional_velocity_effort_and_empty_axis_do_not_block_joint_updates
// TEST-MAP: velocity/effort 可省略；空 axis 使用默认值。
void RobotStatePublisher::receive_joint_state(const Json& message) {
    // 此实现选择：未加载前丢弃状态，成功重载后归零；课程对此携带策略未作规定。
    // Pre-load state is discarded; a successful description reload starts at zero.
    if (!robot_) return;
    try {
        const auto& names=message.at("name").array();
        const auto& values=message.at("position").array();
        const auto& stamp=message.at("header").at("stamp");
        if (names.size()!=values.size() || !stamp.at("sec").is_number() ||
            !stamp.at("nanosec").is_number()) return;
        std::map<std::string,double> received,positions;
        // 每条消息新建 positions，表达“完整替换”而非增量合并；不能沿用上一条的 map。
        for (std::size_t i=0;i<names.size();++i)
            received[names[i].string()]=values[i].number();
        for (const auto& joint:robot_->joints) {
            auto found=received.find(joint.name);
            if (joint.type!="fixed" && found!=received.end()) positions.emplace(*found);
        }
        // Build a fresh complete snapshot before replacing the current one.
        // Omitted joints default to zero; velocity and effort are ignored.
        auto candidate=joint_configuration_tf(*robot_,positions,stamp);
        // stamp 随快照保存并原样转发；不能改为系统时间，也不能拒绝时间戳倒退的消息。
        tf_message_=std::move(candidate);
        next_publish_={};
    } catch (const std::exception&) {
        // Malformed external updates leave the previous complete snapshot intact.
    }
}
}
