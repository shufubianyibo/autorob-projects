// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "robot.hpp"
#include "pugixml.hpp"
#include <cmath>
#include <cstdlib>
#include <locale>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
namespace project3 {
namespace {
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_invalid_descriptions_preserve_model
// TEST-MAP: 非法字段、几何或树结构必须拒绝，保留旧模型。
void require(bool condition, const std::string& reason) {
    if (!condition) throw std::runtime_error(reason);
}
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_invalid_descriptions_preserve_model
// TEST-MAP: 非法字段、几何或树结构必须拒绝，保留旧模型。
std::string attribute(pugi::xml_node node, const char* key) {
    require(bool(node.attribute(key)), std::string(node.name())+" missing "+key);
    return node.attribute(key).value();
}
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_real_xml_defaults_and_large_description
// TEST-MAP: XML 默认值、实体、数值格式和大型真实模型。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_wrong_vector_lengths_and_bad_fixed_axis_reject_without_replacing_robot
// TEST-MAP: 严格要求三个合法数值；错误输入不替换模型。
double number(const std::string& text) {
    // 数值必须完整匹配十进制/科学计数法，不能把 "1junk" 的前缀当作合法数。
    static const std::regex decimal(R"([+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?)");
    require(std::regex_match(text, decimal), "invalid number: "+text);
    // strtod accepts decimal underflow as zero, unlike stod's range exception.
    const double result=std::strtod(text.c_str(), nullptr);
    require(std::isfinite(result), "non-finite number");
    return result;
}
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_wrong_vector_lengths_and_bad_fixed_axis_reject_without_replacing_robot
// TEST-MAP: 严格要求三个合法数值；错误输入不替换模型。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_missing_axis_means_positive_x_not_z
// TEST-MAP: 缺省运动轴为正 X；不能误改为 Z。
Vector3 vector(pugi::xml_attribute attr, Vector3 fallback) {
    // 缺属性才用默认值；显式给了属性就必须恰好有三个数字，空串不是缺省。
    if (!attr) return fallback;
    std::istringstream input(attr.value()); input.imbue(std::locale::classic());
    Vector3 result{}; std::string token;
    for (auto& value:result) {
        require(bool(input>>token), "vector needs three numbers");
        value=number(token);
    }
    require(!(input>>token), "vector has more than three numbers");
    return result;
}
// TEST-MAP: tests/test_fk.py -> test_support/test_phase3.py::Phase3Tests.test_rotations_branching_and_generic_names
// TEST-MAP: RPY 顺序、分支与任意命名的零配置 FK。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_wrong_vector_lengths_and_bad_fixed_axis_reject_without_replacing_robot
// TEST-MAP: 严格要求三个合法数值；错误输入不替换模型。
Origin origin(pugi::xml_node node) {
    return {vector(node.attribute("xyz"), {0,0,0}), vector(node.attribute("rpy"), {0,0,0})};
}
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_invalid_descriptions_preserve_model
// TEST-MAP: 非法字段、几何或树结构必须拒绝，保留旧模型。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_all_four_visual_shapes_are_accepted_without_loading_mesh_files
// TEST-MAP: 四种几何合法；解析不要求 mesh 文件实际存在。
void visual(pugi::xml_node node) {
    // 只验证第一个 visual 的格式，不读取 mesh 文件，也不把 visual.origin 加到 FK。
    // FK 坐标由 joint.origin 决定；几何、碰撞体和惯性坐标不是 link 的运动变换。
    if (!node) return;
    (void)origin(node.child("origin"));
    pugi::xml_node shape;
    for (auto child:node.child("geometry").children())
        if (child.type()==pugi::node_element) { shape=child; break; }
    const std::string type=shape.name();
    if (type=="box") {
        (void)attribute(shape,"size"); (void)vector(shape.attribute("size"),{});
    } else if (type=="cylinder") {
        (void)number(attribute(shape,"radius")); (void)number(attribute(shape,"length"));
    } else if (type=="sphere") (void)number(attribute(shape,"radius"));
    else if (type=="mesh") {
        (void)attribute(shape,"filename"); (void)vector(shape.attribute("scale"),{1,1,1});
    } else throw std::runtime_error("invalid visual geometry");
}
}
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_invalid_descriptions_preserve_model
// TEST-MAP: 非法字段、几何或树结构必须拒绝，保留旧模型。
// TEST-MAP: tests/test_urdf.py -> test_support/test_phase2.py::Phase2Tests.test_real_xml_defaults_and_large_description
// TEST-MAP: XML 默认值、实体、数值格式和大型真实模型。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_nested_joint_and_link_tags_are_not_robot_members
// TEST-MAP: 仅解析 robot 直接子成员，避免嵌套标签混入树。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_visual_collision_inertia_and_mimic_do_not_change_fk
// TEST-MAP: 忽略的几何/惯性/mimic 信息不能改变关节 FK。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_contract.py::ContractTests.test_missing_axis_means_positive_x_not_z
// TEST-MAP: 缺省运动轴为正 X；不能误改为 Z。
// TEST-MAP: tests/test_edge_cases.py -> test_support/test_phase7.py::Phase7Tests.test_large_actual_tree_and_successive_replacements
// TEST-MAP: 1000 关节完整遍历；反复替换无旧节点残留。
Robot parse_robot(const std::string& text) {
    // 先在局部 result 中完成解析和整棵树验证；异常时调用方仍持有原来的机器人。
    // 注意：部分异常输入在课程规范中是 UNSPECIFIED；这里选择严格拒绝。
    require(text.find('\0')==std::string::npos, "NUL in XML");
    pugi::xml_document document;
    // Fragment mode retains outside-root text for explicit validation.
    const auto parsed=document.load_buffer(text.data(),text.size(),
        pugi::parse_default|pugi::parse_fragment,pugi::encoding_utf8);
    require(bool(parsed),std::string("invalid XML: ")+parsed.description());
    pugi::xml_node robot;
    for (auto node:document.children()) {
        if (node.type()==pugi::node_element) {
            require(!robot,"multiple XML roots"); robot=node;
        } else if (node.type()==pugi::node_pcdata || node.type()==pugi::node_cdata)
            require(std::string(node.value()).find_first_not_of(" \t\r\n")==std::string::npos,"text outside XML root");
    }
    require(std::string(robot.name())=="robot","root must be robot");
    Robot result; result.name=robot.attribute("name").as_string("robot");
    std::map<std::string,std::size_t> links;
    // 两遍解析：先收集 link，再解析 joint，允许 joint 在 XML 中出现在 link 之前。
    // 只读 robot 的直接子元素，不能递归搜出 transmission/gazebo 里的同名标签。
    for (auto node:robot.children("link")) {
        auto name=attribute(node,"name");
        require(links.emplace(name,result.links.size()).second,"duplicate link name");
        result.links.push_back(name); visual(node.child("visual"));
    }
    require(!result.links.empty(),"robot has no links");
    result.children.resize(result.links.size());
    std::vector<bool> has_parent(result.links.size(),false);
    // children[parent] 保存的是关节下标，不是 child link 下标，二者不能混用。
    std::set<std::string> joint_names;
    for (auto node:robot.children("joint")) {
        Joint joint; joint.name=attribute(node,"name"); joint.type=attribute(node,"type");
        require(joint_names.insert(joint.name).second,"duplicate joint name");
        require(joint.type=="fixed" || joint.type=="revolute" || joint.type=="continuous" || joint.type=="prismatic","unsupported joint type");
        auto parent=links.find(attribute(node.child("parent"),"link"));
        auto child=links.find(attribute(node.child("child"),"link"));
        require(parent!=links.end() && child!=links.end(),"unknown joint link");
        joint.parent=parent->second; joint.child=child->second;
        require(joint.parent!=joint.child && !has_parent[joint.child],"invalid child ownership");
        has_parent[joint.child]=true;
        joint.origin=origin(node.child("origin"));
        joint.axis=vector(node.child("axis").attribute("xyz"),{1,0,0});
        // 缺省运动轴为 +X。fixed 不产生运动，允许零轴，但显式轴的语法仍须合法。
        require(joint.type=="fixed" || joint.axis!=Vector3{0,0,0},"zero movable axis");
        if (joint.type=="revolute" || joint.type=="prismatic") {
            auto limit=node.child("limit"); require(bool(limit),"joint requires limit");
            joint.lower=limit.attribute("lower")?number(limit.attribute("lower").value()):0;
            joint.upper=limit.attribute("upper")?number(limit.attribute("upper").value()):0;
        }
        result.children[joint.parent].push_back(result.joints.size());
        result.joints.push_back(std::move(joint));
    }
    std::size_t roots=0;
    // 根由入度为零确定，不能假设是 links[0]，也不能写死为 base_link。
    for (std::size_t i=0;i<has_parent.size();++i)
        if (!has_parent[i]) { result.root=i; ++roots; }
    require(roots==1,"robot needs exactly one root");
    // 唯一根不保证连通：还可能存在与根隔离的环。必须遍历并检查访问总数。
    // 使用显式栈而非递归，长链不会随关节数量增加 C++ 调用栈深度。
    std::vector<std::size_t> pending{result.root};
    std::vector<bool> seen(result.links.size(),false); std::size_t count=0;
    while (!pending.empty()) {
        auto link=pending.back(); pending.pop_back();
        require(!seen[link],"cycle in robot"); seen[link]=true; ++count;
        for (auto index:result.children[link]) pending.push_back(result.joints[index].child);
    }
    require(count==result.links.size(),"disconnected robot");
    return result;
}
}
