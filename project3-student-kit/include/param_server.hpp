#pragma once
#include "middleware.hpp"

namespace project3 {
// 中文导读：name -> (任意 JSON 值, 独立版本号)，不是 URDF 解析器。
class ParamServer {
public:
    explicit ParamServer(pendularm::Router& router);
    ~ParamServer();
    ParamServer(const ParamServer&) = delete;
    ParamServer& operator=(const ParamServer&) = delete;
private:
    struct Parameter {
        pendularm::Json value;
        std::uint64_t version = 0;
    };
    pendularm::Router& router_;
    pendularm::Router::Endpoint endpoint_;
    std::map<std::string, Parameter> parameters_;
    void receive(const pendularm::Json& message);
};
}
