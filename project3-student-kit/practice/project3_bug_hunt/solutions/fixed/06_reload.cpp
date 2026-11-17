#include "lab.hpp"
#include <exception>
namespace hunt {
bool Loader::load(const std::string& xml,int version) {
    processed=version;
    try {
        Robot candidate=parse_robot(xml);
        loaded=version;
        positions.clear();
        robot=std::move(candidate);
        has_robot=true;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}
}
