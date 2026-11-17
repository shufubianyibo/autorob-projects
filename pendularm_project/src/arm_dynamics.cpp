#include "arm_dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pendularm {
// 通用 n 连杆拉格朗日动力学：M(q)*qddot + H(q,v) + G(q) = tau。
// H 已经是 C(q,v)*v 的向量，不是还需要再乘一次速度的矩阵。
namespace {

struct Point { double x=0,y=0; };

void validate(const Vector& q,const Vector& velocity,const Vector& masses,
              const Vector& lengths,double gravity) {
    const auto n=q.size();
    if ((n!=2 && n!=3) || velocity.size()!=n || masses.size()!=n || lengths.size()!=n)
        throw std::invalid_argument("arm dynamics requires matching 2- or 3-element vectors");
    if (!std::isfinite(gravity) || gravity<0)
        throw std::invalid_argument("gravity must be nonnegative and finite");
    for (std::size_t i=0;i<n;++i) {
        if (!std::isfinite(q[i]) || !std::isfinite(velocity[i]))
            throw std::invalid_argument("arm state must be finite");
        if (!std::isfinite(masses[i]) || masses[i]<=0 ||
            !std::isfinite(lengths[i]) || lengths[i]<=0)
            throw std::invalid_argument("masses and lengths must be positive and finite");
    }
}

} // namespace

DynamicsTerms ArmDynamics::terms(const Vector& q,const Vector& velocity,
                                  const Vector& masses,const Vector& lengths,
                                  double gravity_magnitude) {
    validate(q,velocity,masses,lengths,gravity_magnitude);
    const std::size_t n=q.size();
    Vector phi(n);
    // q 为相对关节角；phi 为连杆的世界角，必须累加前面的关节角。
    for (std::size_t i=0;i<n;++i) phi[i]=q[i]+(i?phi[i-1]:0.0);

    // J[i][j] 是连杆 i 质心对关节 j 的线速度雅可比列；j>i 时为零。
    std::vector<std::vector<Point>> jacobian(n,std::vector<Point>(n));
    // derivative[i][j][c] = d J[i][j] / d q[c]，用于解析计算 dM/dq。
    std::vector<std::vector<std::vector<Point>>> derivative(
        n,std::vector<std::vector<Point>>(n,std::vector<Point>(n)));
    for (std::size_t i=0;i<n;++i) {
        for (std::size_t j=0;j<=i;++j) {
            for (std::size_t k=j;k<=i;++k) {
                const double coefficient=(k==i?0.5*lengths[i]:lengths[k]);
                // 质心只走到自身连杆的半长；经过的上游连杆贡献完整长度。
                jacobian[i][j].x-=coefficient*std::sin(phi[k]);
                jacobian[i][j].y+=coefficient*std::cos(phi[k]);
                for (std::size_t c=0;c<=k;++c) {
                    derivative[i][j][c].x-=coefficient*std::cos(phi[k]);
                    derivative[i][j][c].y-=coefficient*std::sin(phi[k]);
                }
            }
        }
    }

    Matrix mass(n,Vector(n));
    // dmass[c][a][b] = ∂M_ab/∂q_c；下标顺序尤其容易在 Christoffel 项中写错。
    std::vector<Matrix> dmass(n,Matrix(n,Vector(n)));
    Vector gravity(n);
    for (std::size_t i=0;i<n;++i) {
        const double inertia=masses[i]*lengths[i]*lengths[i]/12.0;
        // 均匀杆的质心转动惯量 m*l^2/12，叠加平动项 m*J_a·J_b。
        for (std::size_t a=0;a<=i;++a) {
            gravity[a]+=masses[i]*gravity_magnitude*jacobian[i][a].y;
            // 世界重力朝 -y；势能 U=m*g*y，因此 G=∂U/∂q 的符号为正。
            for (std::size_t b=0;b<=i;++b) {
                const auto& ja=jacobian[i][a];
                const auto& jb=jacobian[i][b];
                mass[a][b]+=masses[i]*(ja.x*jb.x+ja.y*jb.y)+inertia;
                for (std::size_t c=0;c<n;++c) {
                    const auto& da=derivative[i][a][c];
                    const auto& db=derivative[i][b][c];
                    dmass[c][a][b]+=masses[i]*(da.x*jb.x+da.y*jb.y+
                                                       ja.x*db.x+ja.y*db.y);
                }
            }
        }
    }

    Vector coriolis(n);
    for (std::size_t a=0;a<n;++a)
        for (std::size_t b=0;b<n;++b)
            for (std::size_t c=0;c<n;++c) {
                const double christoffel=0.5*(dmass[c][a][b]+dmass[b][a][c]-dmass[a][b][c]);
                // Γ_abc=1/2(∂c M_ab+∂b M_ac−∂a M_bc)，H_a=ΣΓ_abc*v_b*v_c。
                coriolis[a]+=christoffel*velocity[b]*velocity[c];
            }
    return {std::move(mass),std::move(coriolis),std::move(gravity)};
}

Vector ArmDynamics::solve(Matrix matrix,Vector rhs) {
    const std::size_t n=matrix.size();
    if (n==0 || rhs.size()!=n) throw std::invalid_argument("linear-system dimensions mismatch");
    for (const auto& row:matrix) if (row.size()!=n) throw std::invalid_argument("matrix must be square");
    for (std::size_t column=0;column<n;++column) {
        // 部分选主元：找绝对值最大的候选；交换矩阵行时必须同时交换 rhs。
        std::size_t pivot=column;
        for (std::size_t row=column+1;row<n;++row)
            if (std::abs(matrix[row][column])>std::abs(matrix[pivot][column])) pivot=row;
        if (!std::isfinite(matrix[pivot][column]) || std::abs(matrix[pivot][column])<1e-12)
            throw std::runtime_error("singular arm mass matrix");
        std::swap(matrix[column],matrix[pivot]);
        std::swap(rhs[column],rhs[pivot]);
        for (std::size_t row=column+1;row<n;++row) {
            const double factor=matrix[row][column]/matrix[column][column];
            matrix[row][column]=0;
            for (std::size_t k=column+1;k<n;++k) matrix[row][k]-=factor*matrix[column][k];
            rhs[row]-=factor*rhs[column];
        }
    }
    Vector result(n);
    // 从最后一行向上回代，不显式形成 M 的逆矩阵。
    for (std::size_t offset=0;offset<n;++offset) {
        const std::size_t row=n-1-offset;
        double value=rhs[row];
        for (std::size_t column=row+1;column<n;++column) value-=matrix[row][column]*result[column];
        result[row]=value/matrix[row][row];
        if (!std::isfinite(result[row])) throw std::runtime_error("nonfinite arm acceleration");
    }
    return result;
}

Vector ArmDynamics::acceleration(const Vector& q,const Vector& velocity,
                                  const Vector& effort,const Vector& masses,
                                  const Vector& lengths,double gravity_magnitude) {
    if (effort.size()!=q.size()) throw std::invalid_argument("effort dimension mismatch");
    auto dynamics=terms(q,velocity,masses,lengths,gravity_magnitude);
    Vector rhs(q.size());
    // 外力矩减去惯性耦合项和重力负载；加减号决定自由落体的方向。
    for (std::size_t i=0;i<q.size();++i) rhs[i]=effort[i]-dynamics.coriolis[i]-dynamics.gravity[i];
    return solve(std::move(dynamics.mass),std::move(rhs));
}

double ArmDynamics::kinetic_energy(const Vector& q,const Vector& velocity,
                                    const Vector& masses,const Vector& lengths) {
    auto dynamics=terms(q,velocity,masses,lengths,0);
    // T=1/2*v^T*M*v；无外力且无重力时可用于检测数值能量漂移。
    double energy=0;
    for (std::size_t i=0;i<q.size();++i)
        for (std::size_t j=0;j<q.size();++j)
            energy+=0.5*velocity[i]*dynamics.mass[i][j]*velocity[j];
    return energy;
}

double ArmDynamics::potential_energy(const Vector& q,const Vector& masses,
                                      const Vector& lengths,double gravity_magnitude) {
    validate(q,Vector(q.size(),0),masses,lengths,gravity_magnitude);
    double phi=0,y=0,potential=0;
    // y 跟踪上游末端高度，center_y 是当前杆质心高度；U=Σm*g*center_y。
    for (std::size_t i=0;i<q.size();++i) {
        phi+=q[i];
        const double center_y=y+0.5*lengths[i]*std::sin(phi);
        potential+=masses[i]*gravity_magnitude*center_y;
        y+=lengths[i]*std::sin(phi);
    }
    return potential;
}

} // namespace pendularm
