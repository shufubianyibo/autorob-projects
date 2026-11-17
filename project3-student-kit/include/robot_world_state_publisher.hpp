#pragma once
#include "middleware.hpp"
#include "transforms.hpp"
namespace project3 {
// 中文导读：保存最新整帧边集与独立的 global_pose，按树累计生成世界矩阵。
class RobotWorldStatePublisher {
public:
    explicit RobotWorldStatePublisher(pendularm::Router& router);
    ~RobotWorldStatePublisher();
    RobotWorldStatePublisher(const RobotWorldStatePublisher&)=delete;
    RobotWorldStatePublisher& operator=(const RobotWorldStatePublisher&)=delete;
    void tick();
private:
    struct Edge { std::string parent, child; Matrix4 local; };
    pendularm::Router& router_;
    pendularm::Router::Endpoint endpoint_;
    pendularm::Router::Clock::time_point next_publish_{};
    Matrix4 global_=identity_matrix();
    pendularm::Json stamp_, message_;
    std::vector<Edge> edges_;
    bool received_tf_=false;
    void receive(const pendularm::Json& message);
    pendularm::Json compose(const std::vector<Edge>& edges, const pendularm::Json& stamp,
                           const Matrix4& global) const;
};
}
