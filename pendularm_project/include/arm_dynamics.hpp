#pragma once

#include <vector>

namespace pendularm {

using Vector = std::vector<double>;
using Matrix = std::vector<Vector>;

struct DynamicsTerms {
    // M 为质量矩阵，coriolis 为合并后的 H=C*v，gravity 为重力负载 G。
    Matrix mass;
    Vector coriolis;
    Vector gravity;
};

// 二/三连杆共用均匀杆串联动力学；关节角为相对角，世界角为 q[0]+...+q[i]。
class ArmDynamics {
public:
    static DynamicsTerms terms(const Vector& q,const Vector& velocity,
                               const Vector& masses,const Vector& lengths,
                               double gravity);
    static Vector acceleration(const Vector& q,const Vector& velocity,
                               const Vector& effort,const Vector& masses,
                               const Vector& lengths,double gravity);
    static Vector solve(Matrix matrix,Vector rhs);
    static double kinetic_energy(const Vector& q,const Vector& velocity,
                                 const Vector& masses,const Vector& lengths);
    static double potential_energy(const Vector& q,const Vector& masses,
                                   const Vector& lengths,double gravity);
};

} // namespace pendularm
