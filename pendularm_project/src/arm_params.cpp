#include "arm_params.hpp"
#include <stdexcept>

namespace pendularm {
// 参数由此节点统一持有，动力学与 IK 都读取这份实时状态；空请求仅查询。
namespace {
constexpr const char* service="/arm_sim/set_params";
Json array(const std::vector<double>& values) {
    Json::Array result;
    for (double value:values) result.push_back(Json::number(value));
    return result;
}
std::vector<double> positive_array(const Json& value,std::size_t size) {
    if (!value.is_array() || value.array().size()!=size)
        throw std::invalid_argument("must contain one positive finite number per link");
    std::vector<double> result;
    for (const auto& item:value.array()) {
        if (!item.is_number()) throw std::invalid_argument("entries must be positive finite numbers");
        double number=item.number();
        if (number<=0) throw std::invalid_argument("entries must be positive finite numbers");
        result.push_back(number);
    }
    return result;
}
}
ArmParameters::ArmParameters(Router& router,std::size_t links)
    : router_(router),masses_(links,1),lengths_(links,1) {
    if (links!=2 && links!=3) throw std::invalid_argument("arm requires 2 or 3 links");
    endpoint_=router_.connect([this](const Json& message){receive(message);});
    router_.receive(endpoint_,Json::Object{{"op","advertise_service"},{"service",service},{"type","arm_sim/SetParams"}});
}
ArmParameters::~ArmParameters() { router_.disconnect(endpoint_); }
Json ArmParameters::snapshot() const {
    return Json::Object{{"gravity",Json::number(gravity_)},{"masses",array(masses_)},{"lengths",array(lengths_)}};
}
void ArmParameters::receive(const Json& message) {
    if (message.at("op").string()!="call_service") return;
    const auto& args=message.at("args");
    std::string errors;
    if (!args.is_object()) errors="args must be an object";
    else {
        // 每个可选字段独立验证并提交：坏字段保留旧值，同请求的好字段照常生效。
        // 因此 result=false 不代表整份请求回滚；values 始终回显最终状态。
        for (const auto* field:{"gravity","masses","lengths"}) {
            const auto* value=args.find(field);
            if (!value) continue;
            try {
                if (std::string(field)=="gravity") {
                    if (!value->is_number()) throw std::invalid_argument("must be a nonnegative finite number");
                    double gravity=value->number();
                    if (gravity<0) throw std::invalid_argument("must be a nonnegative finite number");
                    gravity_=gravity;
                } else {
                    auto& target=std::string(field)=="masses"?masses_:lengths_;
                    target=positive_array(*value,target.size());
                }
            } catch (const std::exception& e) {
                if (!errors.empty()) errors+="; ";
                errors+=std::string(field)+": "+e.what();
            }
        }
    }
    router_.receive(endpoint_,Json::Object{{"op","service_response"},{"service",service},
        {"id",message.at("id")},{"values",snapshot()},{"result",errors.empty()},{"status",errors}});
}
}
