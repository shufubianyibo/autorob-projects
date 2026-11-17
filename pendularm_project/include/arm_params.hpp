#pragma once
#include "middleware.hpp"
#include <vector>

namespace pendularm {
// 持有实时质量、长度和重力；动力学与 IK 共用此状态，不能缓存启动时默认值。
class ArmParameters {
public:
    ArmParameters(Router& router,std::size_t links);
    ~ArmParameters();
    ArmParameters(const ArmParameters&)=delete;
    ArmParameters& operator=(const ArmParameters&)=delete;
    double gravity() const { return gravity_; }
    const std::vector<double>& masses() const { return masses_; }
    const std::vector<double>& lengths() const { return lengths_; }
private:
    Router& router_;
    Router::Endpoint endpoint_;
    double gravity_=9.81;
    std::vector<double> masses_,lengths_;
    void receive(const Json& message);
    Json snapshot() const;
};
}
