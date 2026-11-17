#pragma once
#include "expr.hpp"
#include "integrators.hpp"
#include "middleware.hpp"
#include <deque>

namespace pendularm {
class Checkpoint {
    // 独立积分任务队列；不持有、不修改实时机械臂状态。
public:
    explicit Checkpoint(Router& router);
    ~Checkpoint();
    Checkpoint(const Checkpoint&)=delete;
    Checkpoint& operator=(const Checkpoint&)=delete;
    // 每轮至多 256 步、约 2ms，各请求轮转，避免长任务饿死短任务。
    bool tick();
    static constexpr std::size_t max_steps=100000;
private:
    struct Job {
        std::string id;
        Expression expression;
        Integrator method;
        double dt;
        std::size_t steps, completed=0;
        State state;
        Json::Array times, positions, velocities;
    };
    Router& router_;
    Router::Endpoint endpoint_;
    std::deque<Job> jobs_;
    std::size_t reserved_steps_=0;
    void receive(const Json& message);
    void reply(const std::string& id,Json values,bool result,const std::string& status);
};
}
