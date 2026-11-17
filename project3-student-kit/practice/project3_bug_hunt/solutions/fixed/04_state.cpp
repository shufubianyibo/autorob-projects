#include "lab.hpp"
namespace hunt {
void Snapshot::update(const Robot& robot, const std::vector<std::string>& names,
                      const std::vector<double>& values, int incoming_sec,
                      int incoming_nanosec) {
    positions.clear();
    for (std::size_t i=0; i<names.size(); ++i) {
        for (const auto& joint:robot.joints) {
            if (joint.name==names[i] && joint.type!="fixed")
                positions[names[i]]=values[i];
        }
    }
    sec=incoming_sec;
    nanosec=incoming_nanosec;
}
}
