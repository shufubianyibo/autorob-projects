// TEST-MAP: 以下关联是端到端行为检查，不代表每个分支都有独立单元测试。
// TEST-MAP: tests/ 是提交入口；具体断言在 test_support/。考试环境可能移除注释。
#include "param_server.hpp"

namespace project3 {
using pendularm::Json;

// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
ParamServer::ParamServer(pendularm::Router& router) : router_(router) {
    endpoint_ = router_.connect([this](const Json& message) { receive(message); });
    for (const auto* service : {"/param_server/set_param", "/param_server/get_param"}) {
        router_.receive(endpoint_, Json::Object{
            {"op", "advertise_service"}, {"service", service}, {"type", "project3/Parameter"}});
    }
}

// TEST-MAP: 五组提交测试无针对本函数的独立断言；正常路径可能被端到端调用，不能视为完整覆盖。
ParamServer::~ParamServer() { router_.disconnect(endpoint_); }

// TEST-MAP: tests/test_parameters.py -> test_support/external.py::Parameters.test_values_roundtrip_and_versions_are_per_parameter
// TEST-MAP: 保存任意 JSON 值；版本按参数独立递增。
// TEST-MAP: tests/test_parameters.py -> test_support/external.py::Parameters.test_missing_parameters_and_invalid_names_do_not_succeed
// TEST-MAP: 缺失参数和非法名称必须返回失败。
void ParamServer::receive(const Json& message) {
    // 参数服务只存任意 JSON，不验证 URDF。存储成功和模型接受是两个不同阶段。
    if (message.at("op").string() != "call_service") return;
    const auto& service = message.at("service").string();
    const auto& args = message.at("args");
    const auto* name = args.find("name");
    bool success = false;
    std::string status;
    Json values = Json::Object{{"value", nullptr}, {"version", Json::number(0)}};

    if (!name || !name->is_string()) {
        status = "name must be a string";
    } else if (service == "/param_server/set_param") {
        auto& parameter = parameters_[name->string()];
        // 版本保存在每个参数内部：两个不同名字的第一次 set 都得到版本 1。
        const auto* value = args.find("value");
        parameter.value = value ? *value : Json();
        ++parameter.version;
        // Preserve integer precision without passing the version through double.
        values = Json::Object{{"version", Json::parse(std::to_string(parameter.version))}};
        success = true;
    } else {
        auto found = parameters_.find(name->string());
        // 查询不能用 operator[]：读取一个不存在的名字不应顺便创建参数。
        if (found == parameters_.end()) {
            status = "parameter has not been set";
        } else {
            values = Json::Object{{"value", found->second.value},
                {"version", Json::parse(std::to_string(found->second.version))}};
            success = true;
        }
    }
    router_.receive(endpoint_, Json::Object{
        {"op", "service_response"}, {"service", service}, {"id", message.at("id")},
        {"values", values}, {"result", success}, {"status", status}});
}
}
