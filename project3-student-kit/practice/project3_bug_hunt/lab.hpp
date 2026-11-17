#pragma once
// 练习公共接口；复用真实项目的类型、XML 解析和正确的基础变换函数。
#include "robot.hpp"
#include "transforms.hpp"
#include <map>
#include <string>
#include <vector>

namespace hunt {
using namespace project3;
struct Snapshot {
    std::map<std::string,double> positions;
    int sec=0, nanosec=0;
    void update(const Robot&, const std::vector<std::string>&,
                const std::vector<double>&, int, int);
};
struct Edge { std::string parent, child; Matrix4 local; };
struct World {
    std::map<std::string,Edge> edges;
    Matrix4 global=identity_matrix();
    std::map<std::string,Matrix4> update(const std::vector<Edge>& incoming);
};
struct Loader {
    Robot robot;
    bool has_robot=false;
    int processed=0, loaded=0;
    std::map<std::string,double> positions;
    bool load(const std::string& xml, int version);
};
Matrix4 multiply(const Matrix4&, const Matrix4&);
Matrix4 local_tf(const Joint&, double);
Joint read_joint(const std::string& xml);
}
