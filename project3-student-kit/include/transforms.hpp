#pragma once
#include "json.hpp"
#include "robot.hpp"
#include <map>

namespace project3 {
// 中文导读：所有公式作用于列向量；A*B 表示先 B 再 A。角度均为弧度。
// Quaternion 是 x,y,z,w；Matrix4 是列优先，平移位于下标 12、13、14。
// Quaternion components follow the wire convention x, y, z, w.
using Quaternion = std::array<double, 4>;
// Column-major homogeneous matrices: index = 4 * column + row.
using Matrix4 = std::array<double, 16>;
Matrix4 identity_matrix();
Matrix4 pose_matrix(const Vector3& xyz, const Quaternion& q);
Matrix4 multiply(const Matrix4& parent, const Matrix4& local);
Quaternion quaternion_from_rpy(const Vector3& rpy);
pendularm::Json zero_configuration_tf(const Robot& robot);
pendularm::Json joint_configuration_tf(const Robot& robot,
    const std::map<std::string,double>& positions, const pendularm::Json& stamp);
}
