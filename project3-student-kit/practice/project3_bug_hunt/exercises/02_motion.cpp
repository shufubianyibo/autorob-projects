#include "lab.hpp"
#include <cmath>
namespace hunt {
Matrix4 local_tf(const Joint& joint, double position) {
    const auto origin = pose_matrix(joint.origin.xyz,
                                    quaternion_from_rpy(joint.origin.rpy));
    auto motion = identity_matrix();
    if (joint.type == "prismatic") {
        const double norm = std::hypot(joint.axis[0],joint.axis[1],joint.axis[2]);
        for (int i=0; i<3; ++i)
            motion[12+i] = position * joint.axis[i] / norm;
    } else if (joint.type == "revolute" || joint.type == "continuous") {
        const double norm = std::hypot(joint.axis[0],joint.axis[1],joint.axis[2]);
        const double s = std::sin(position/2);
        Quaternion q{joint.axis[0]/norm*s, joint.axis[1]/norm*s,
                     joint.axis[2]/norm*s, std::cos(position/2)};
        motion = pose_matrix({0,0,0},q);
    }
    return project3::multiply(motion,origin);
}
}
