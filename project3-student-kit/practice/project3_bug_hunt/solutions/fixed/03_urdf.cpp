#include "lab.hpp"
#include "pugixml.hpp"
#include <sstream>
#include <stdexcept>
namespace hunt {
Joint read_joint(const std::string& xml) {
    pugi::xml_document doc;
    if (!doc.load_string(xml.c_str())) throw std::runtime_error("invalid XML");
    const auto node=doc.child("joint");
    Joint result;
    result.name=node.attribute("name").as_string();
    result.type=node.attribute("type").as_string();
    result.axis={1,0,0};
    if (const auto attr=node.child("axis").attribute("xyz")) {
        std::istringstream stream(attr.value());
        if (!(stream>>result.axis[0]>>result.axis[1]>>result.axis[2]))
            throw std::runtime_error("axis needs three numbers");
        std::string extra;
        if (stream>>extra) throw std::runtime_error("extra axis component");
    }
    const auto limit=node.child("limit");
    if (result.type=="revolute" || result.type=="prismatic") {
        if (!limit) throw std::runtime_error("missing limit");
        result.lower=limit.attribute("lower").as_double(0);
        result.upper=limit.attribute("upper").as_double(0);
    }
    return result;
}
}
