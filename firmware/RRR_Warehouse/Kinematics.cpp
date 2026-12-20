#include "Kinematics.hpp"

#include <math.h>

namespace {
constexpr double kDeg = 180.0 / M_PI;
constexpr double kRad = M_PI / 180.0;
constexpr double kEps = 1e-6;

inline double clamp1(double v) { return v < -1.0 ? -1.0 : (v > 1.0 ? 1.0 : v); }
inline double fabsd(double v)  { return v < 0 ? -v : v; }
}  // namespace

Kinematics::Kinematics(double d1, double a2, double a3, double rise, const JointLimits& limits)
    : d1_(d1), a2_(a2), a3_(sqrt(a3 * a3 + rise * rise)), e3_(-atan2(rise, a3)), lim_(limits) {}

double Kinematics::minReach() const { return fabsd(a2_ - a3_); }

Vec3 Kinematics::forward(const JointAngles& q) const {
    const double t1 = q.j1 * kRad;
    const double t2 = q.j2 * kRad;
    const double t3 = q.j3 * kRad + e3_;

    const double r = a2_ * sin(t2) + a3_ * sin(t2 + t3);
    Vec3 p;
    p.x = r * cos(t1);
    p.y = r * sin(t1);
    p.z = d1_ + a2_ * cos(t2) + a3_ * cos(t2 + t3);
    return p;
}

bool Kinematics::withinLimits(const JointAngles& q) const {
    const double v[3] = {q.j1, q.j2, q.j3};
    for (int i = 0; i < 3; ++i) {
        if (v[i] < lim_.min[i] - kEps || v[i] > lim_.max[i] + kEps) return false;
    }
    return true;
}

IkResult Kinematics::inverse(const Vec3& p, JointAngles& q_out, ElbowConfig cfg) const {
    if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z)) return IkResult::Invalid;

    // Two base-yaw candidates: face the target (r > 0) or face away from it and
    // reach back over the base (r < 0). The first one inside the limits wins.
    const double rh = sqrt(p.x * p.x + p.y * p.y);
    const double yaw = (rh < 1e-3) ? 0.0 : atan2(p.y, p.x);   // on Z axis -> keep 0
    const double yaw_back = yaw > 0 ? yaw - M_PI : yaw + M_PI;

    IkResult first = IkResult::OutOfReach;
    for (int k = 0; k < 2; ++k) {
        const IkResult res = (k == 0) ? solvePlanar(yaw, rh, p.z, cfg, q_out)
                                      : solvePlanar(yaw_back, -rh, p.z, cfg, q_out);
        if (res == IkResult::Ok) return res;
        if (k == 0) first = res;
        if (rh < 1e-3) break;            // both candidates identical on the Z axis
    }
    return first;
}

IkResult Kinematics::solvePlanar(double t1, double r, double z, ElbowConfig cfg,
                                 JointAngles& q_out) const {
    // Planar 2-link problem in the (r, z') plane, z' from the shoulder.
    const double zp   = z - d1_;
    const double D_sq = r * r + zp * zp;
    const double D    = sqrt(D_sq);

    if (D > a2_ + a3_ + kEps || D < minReach() - kEps) return IkResult::OutOfReach;

    // 3. Elbow (law of cosines). theta3 = pi - interior angle.
    const double cos_phi3 = clamp1((a2_ * a2_ + a3_ * a3_ - D_sq) / (2.0 * a2_ * a3_));
    const double t3_mag   = M_PI - acos(cos_phi3);

    // 4. Shoulder, measured from vertical.
    double alpha = atan2(r, zp);
    if (alpha < -M_PI / 2) alpha += 2.0 * M_PI;   // below and behind: +184 deg, not -176
    const double beta  = (D < kEps) ? 0.0
                         : acos(clamp1((a2_ * a2_ + D_sq - a3_ * a3_) / (2.0 * a2_ * D)));

    double t2, t3;
    if (cfg == ElbowConfig::Up) { t2 = alpha - beta; t3 =  t3_mag; }
    else                        { t2 = alpha + beta; t3 = -t3_mag; }

    JointAngles q;
    q.j1 = t1 * kDeg;
    q.j2 = t2 * kDeg;
    q.j3 = (t3 - e3_) * kDeg;

    if (!isfinite(q.j1) || !isfinite(q.j2) || !isfinite(q.j3)) return IkResult::Invalid;
    if (!withinLimits(q)) return IkResult::JointLimit;

    q_out = q;
    return IkResult::Ok;
}
