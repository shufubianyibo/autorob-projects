#include "arm_dynamics.hpp"
#include "ik_action.hpp"
#include "integrators.hpp"
#include "kinematics.hpp"
#include "pid.hpp"
#include "test_support.hpp"
#include <array>
#include <random>

using namespace pendularm;
using test::near;

// Independent energy oracle: propagate endpoint velocity and angular velocity,
// then sum each rod's translational and rotational kinetic energies. Do not call
// production terms()/energy() to construct an expected mass or Coriolis vector.
double energy(const Vector& q,const Vector& v,const Vector& m,const Vector& l) {
    double phi=0,omega=0,vx=0,vy=0,total=0;
    for (std::size_t i=0;i<q.size();++i) {
        phi+=q[i]; omega+=v[i];
        const double dx=-l[i]*std::sin(phi)*omega;
        const double dy=l[i]*std::cos(phi)*omega;
        const double cx=vx+dx/2,cy=vy+dy/2;
        total+=m[i]*(cx*cx+cy*cy)/2+m[i]*l[i]*l[i]*omega*omega/24;
        vx+=dx; vy+=dy;
    }
    return total;
}
Matrix mass(const Vector& q,const Vector& m,const Vector& l) {
    const auto n=q.size();
    Matrix result(n,Vector(n));
    for (std::size_t a=0;a<n;++a) {
        Vector va(n); va[a]=1;
        result[a][a]=2*energy(q,va,m,l);
        for (std::size_t b=0;b<a;++b) {
            Vector vb(n); vb[b]=1;
            auto both=va; both[b]=1;
            result[a][b]=result[b][a]=energy(q,both,m,l)-energy(q,va,m,l)-energy(q,vb,m,l);
        }
    }
    return result;
}
double potential(const Vector& q,const Vector& m,const Vector& l,double g) {
    double phi=0,height=0,total=0;
    for (std::size_t i=0;i<q.size();++i) {
        phi+=q[i];
        total+=m[i]*g*(height+l[i]*std::sin(phi)/2);
        height+=l[i]*std::sin(phi);
    }
    return total;
}

int main() {
    test::Suite suite;
    struct Method {
        Integrator kind;
        const char* name;
        std::vector<std::array<double,3>> stages; // t, q, v, hand-calculated
        double q,v;
    };
    for (const auto& method:std::vector<Method>{
        {Integrator::euler,"Euler uses old velocity, not semi-implicit Euler",
            {{2,1,2}},1.4,2.2},
        {Integrator::midpoint,"Midpoint advances time, position and velocity at its half stage",
            {{2,1,2},{2.1,1.2,2.1}},1.42,2.3},
        {Integrator::verlet,"Verlet predicts velocity and averages both accelerations",
            {{2,1,2},{2.2,1.42,2.2}},1.42,2.306},
        {Integrator::rk4,"RK4 uses distinct half states and 1:2:2:1 weights for q and v",
            {{2,1,2},{2.1,1.2,2.1},{2.1,1.21,2.15},{2.2,1.43,2.286}},1.4262,2.2926}}) {
        suite.run(method.name,[&] {
            std::size_t calls=0;
            const auto result=step(method.kind,2,.2,{{1},{2}},
                [&](double t,const Vector& q,const Vector& v) {
                    if (calls>=method.stages.size()) throw std::runtime_error("extra acceleration stage");
                    const auto expected=method.stages[calls++];
                    near(t,expected[0],1e-13,"stage time");
                    near(q[0],expected[1],1e-13,"stage position");
                    near(v[0],expected[2],1e-13,"stage velocity");
                    return Vector{t+3*q[0]-2*v[0]};
                });
            if (calls!=method.stages.size()) throw std::runtime_error("missing acceleration stage");
            near(result.q[0],method.q,1e-13,"final position");
            near(result.v[0],method.v,1e-13,"final velocity");
        });
    }

    for (int n:{2,3}) {
        const std::string label=std::to_string(n)+"-link ";
        Vector q{.37,-.81},v{.73,-.29},m{1.4,.6},l{.8,1.3},tau{1.7,-.4};
        if (n==3) { q.push_back(.63); v.push_back(.51); m.push_back(2.1); l.push_back(.7); tau.push_back(.9); }
        suite.run(label+"mass includes rod rotational inertia and relative-angle coupling",[&] {
            auto expected=mass(q,m,l);
            auto actual=ArmDynamics::terms(q,v,m,l,9.81);
            for (int a=0;a<n;++a) for (int b=0;b<n;++b)
                near(actual.mass[a][b],expected[a][b],1e-12,"independent kinetic-energy mass");
        });
        suite.run(label+"Christoffel indices and gravity signs satisfy M*a + H + G = torque",[&] {
            const auto expected_mass=mass(q,m,l);
            constexpr double h=1e-5;
            std::vector<Matrix> derivatives;
            Vector gravity(n);
            for (int c=0;c<n;++c) {
                auto plus=q,minus=q; plus[c]+=h; minus[c]-=h;
                auto mp=mass(plus,m,l),mm=mass(minus,m,l);
                Matrix dm(n,Vector(n));
                for (int a=0;a<n;++a) for (int b=0;b<n;++b) dm[a][b]=(mp[a][b]-mm[a][b])/(2*h);
                derivatives.push_back(dm);
                gravity[c]=(potential(plus,m,l,9.81)-potential(minus,m,l,9.81))/(2*h);
            }
            Vector coriolis(n);
            for (int a=0;a<n;++a) for (int b=0;b<n;++b) for (int c=0;c<n;++c)
                coriolis[a]+=.5*(derivatives[c][a][b]+derivatives[b][a][c]-derivatives[a][b][c])*v[b]*v[c];
            const auto terms=ArmDynamics::terms(q,v,m,l,9.81);
            const auto acceleration=ArmDynamics::acceleration(q,v,tau,m,l,9.81);
            for (int a=0;a<n;++a) {
                near(terms.coriolis[a],coriolis[a],1e-8,"independent Coriolis");
                near(terms.gravity[a],gravity[a],1e-8,"independent gravity gradient");
                double residual=gravity[a]+coriolis[a];
                for (int b=0;b<n;++b) residual+=expected_mass[a][b]*acceleration[b];
                near(residual,tau[a],1e-8,"forward dynamics residual");
            }
        });
        suite.run(label+"IK quadrant and orientation round trips with unequal lengths",[&] {
            std::mt19937 random(307); std::uniform_real_distribution<double> angle(-3.0,3.0);
            for (int sample=0;sample<80;++sample) {
                Vector joints(n); for (double& x:joints) x=angle(random);
                // FK oracle is deliberately independent of Kinematics::forward.
                double x=0,y=0,phi=0;
                for (int i=0;i<n;++i) { phi+=joints[i]; x+=l[i]*std::cos(phi); y+=l[i]*std::sin(phi); }
                IKTarget target{x,y,n==3?std::optional<double>(phi):std::nullopt};
                auto solved=Kinematics::solve(target,l);
                double sx=0,sy=0,heading=0;
                for (int i=0;i<n;++i) { heading+=solved[i]; sx+=l[i]*std::cos(heading); sy+=l[i]*std::sin(heading); }
                near(sx,x,1e-10,"IK round-trip x"); near(sy,y,1e-10,"IK round-trip y");
                if (n==3) near(std::remainder(heading-phi,2*std::acos(-1.0)),0,1e-10,"IK absolute phi");
            }
        });
    }
    suite.run("PID integral uses dt before effort and derivative uses commanded velocity",[] {
        PIDController pid(2);
        pid.set_kp({0,0}); pid.set_ki({2,3}); pid.set_kd({5,7});
        pid.set_target({1,-2},{.4,-.3}); pid.set_enabled(true);
        auto effort=pid.update({.2,-.5},{.1,.2},.125);
        near(effort[0],1.7,1e-13,"joint 1 effort");
        near(effort[1],-4.0625,1e-13,"joint 2 effort");
    });
    suite.run("PID anti-windup saturates both signs and unwinds when error reverses",[] {
        PIDController pid(2); pid.set_kp({0,0}); pid.set_kd({0,0}); pid.set_ki({1,1});
        pid.set_enabled(true); pid.set_target({1000,-1000},{0,0});
        pid.update({0,0},{0,0},1);
        pid.set_target({-1,1},{0,0});
        auto effort=pid.update({0,0},{0,0},.5);
        near(effort[0],99.5,1e-13,"positive saturation unwinds");
        near(effort[1],-99.5,1e-13,"negative saturation unwinds");
    });
    suite.run("Action dwell uses simulation time, includes epsilon boundary and resets on exit",[] {
        DwellTracker dwell(.1,.25);
        if (dwell.update(1,.1) || dwell.update(1,.1) || dwell.update(1.2,.1))
            throw std::runtime_error("early dwell completion or paused-time accumulation");
        if (!dwell.update(1.25,.1)) throw std::runtime_error("boundary not reached");
        dwell.reset(); dwell.update(2,.05); dwell.update(2.2,.101);
        if (dwell.update(2.25,.05)) throw std::runtime_error("excursion did not clear dwell");
        if (!dwell.update(2.5,.05)) throw std::runtime_error("re-entry did not complete");
        DwellTracker immediate(.1,0);
        if (!immediate.update(0,.1)) throw std::runtime_error("zero hold or epsilon boundary broken");
    });
    return suite.result();
}
