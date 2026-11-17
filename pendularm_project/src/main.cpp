#include "gateway.hpp"
#include "checkpoint.hpp"
#include "arm_params.hpp"
#include "arm_sim.hpp"
#include "ik_action.hpp"
#include "kinematics.hpp"
#include "ik_trial.hpp"
#include <cstdlib>
#include <iostream>
#include <string>

namespace {
volatile std::sig_atomic_t stop_requested=0;
void stop(int) { stop_requested=1; }
}
int main() {
    // 入口负责配置连杆数、创建共享 Router 和各节点，随后进入单线程事件循环。
    try {
        const char* env=std::getenv("ARM_SIM_LINKS");
        std::string links=env?env:"2";
        if (links!="2" && links!="3") {
            std::cerr<<"ARM_SIM_LINKS must be 2 or 3\n"; return 2;
        }
        std::signal(SIGINT,stop); std::signal(SIGTERM,stop);
        std::signal(SIGPIPE,SIG_IGN);
        pendularm::Router router;
        // 构造顺序确保依赖先存在；退出时逆序析构，网关先于内部节点释放。
        pendularm::ArmParameters parameters(router,links=="3"?3:2);
        pendularm::ArmSimulation simulation(router,parameters);
        pendularm::IKNode ik(router,parameters);
        pendularm::IKAction action(router,parameters,ik,simulation);
        pendularm::IKTrial trial(router,simulation);
        pendularm::Checkpoint checkpoint(router);
        pendularm::Gateway gateway(router);
        std::cout<<"Pendularm gateway listening on 127.0.0.1:9095 (links="<<links<<")\n"<<std::flush;
        gateway.run(stop_requested,[&] {
            // 每轮只处理有界工作，使长积分、实时仿真和 TCP 客户端共享执行机会。
            const bool checkpoint_work=checkpoint.tick();
            const bool simulation_work=simulation.tick();
            action.tick();
            trial.tick();
            return checkpoint_work || simulation_work;
        });
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<"pendularm: "<<e.what()<<'\n'; return 1;
    }
}
