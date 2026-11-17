#include "lab.hpp"
#include <exception>
namespace hunt {
bool Loader::load(const std::string& xml,int version) {
    processed=version;
    loaded=version;
    positions.clear();
    try {
        Robot candidate=parse_robot(xml);
        robot=std::move(candidate);
        has_robot=true;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}
}
