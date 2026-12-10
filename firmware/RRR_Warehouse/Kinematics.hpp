// =============================================================================
//  Kinematics.hpp — forward / inverse kinematics of the RRR arm.
//
//  Frame: base at origin, Z up.  J1 = yaw about Z.  J2, J3 are pitch angles
//  measured from the vertical (J2 = J3 = 0 -> arm points straight up).
//
//    r = a2*sin(j2) + a3*sin(j2+j3)
//    x = r*cos(j1),  y = r*sin(j1)
//    z = d1 + a2*cos(j2) + a3*cos(j2+j3)
//
//  Pure math: no Arduino, no exceptions — can be unit-tested on a PC.
// =============================================================================
#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include "Types.hpp"

struct JointLimits {
    double min[3];
    double max[3];
};

class Kinematics {
public:
    Kinematics(double d1, double a2, double a3, const JointLimits& limits);

    Vec3 forward(const JointAngles& q) const;

    // Solves IK for target p. On success writes q_out and returns Ok.
    IkResult inverse(const Vec3& p, JointAngles& q_out,
                     ElbowConfig cfg = ElbowConfig::Up) const;

    bool withinLimits(const JointAngles& q) const;

    double maxReach() const { return a2_ + a3_; }
    double minReach() const;

private:
    // Solves the shoulder/elbow for a fixed base yaw t1 (rad) and signed
    // horizontal reach r (negative = reaching back over the base).
    IkResult solvePlanar(double t1, double r, double z, ElbowConfig cfg,
                         JointAngles& q_out) const;

    double d1_, a2_, a3_;
    JointLimits lim_;
};

#endif  // KINEMATICS_HPP
