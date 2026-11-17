#pragma once
#include <array>
#include <string>
#include <vector>
namespace project3 {
// 中文导读：模型存储拓扑和关节静态参数，当前关节位置由发布节点单独处理。
// xyz 使用米，rpy 使用弧度；parent/child 是 links 中的下标。
using Vector3 = std::array<double, 3>;
struct Origin { Vector3 xyz{0,0,0}, rpy{0,0,0}; };
struct Joint {
    std::string name, type;
    std::size_t parent=0, child=0;
    Origin origin;
    Vector3 axis{1,0,0};
    double lower=0, upper=0;
};
struct Robot {
    std::string name;
    std::vector<std::string> links;
    std::vector<Joint> joints;
    std::vector<std::vector<std::size_t>> children; // 每个 link 的出边关节下标，不是子 link 下标。
    std::size_t root=0;
};
// Throws on invalid input; does not mutate an existing model.
Robot parse_robot(const std::string& text);
}
