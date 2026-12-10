#include "MotionController.hpp"

#include <math.h>
#include "Config.hpp"

namespace {
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline double maxd(double a, double b) { return a > b ? a : b; }

// smoothstep peak velocity = 1.5 x average velocity
constexpr double kProfilePeak = 1.5;

FaultCode ikToFault(IkResult r) {
    return r == IkResult::JointLimit ? FaultCode::JointLimit : FaultCode::Unreachable;
}
const char* ikToMsg(IkResult r) {
    switch (r) {
        case IkResult::OutOfReach: return "target out of reach";
        case IkResult::JointLimit: return "target violates joint limits";
        default:                   return "invalid target";
    }
}

constexpr CmdResult kOk = {true, FaultCode::None, "ok"};
}  // namespace

MotionController::MotionController(Kinematics& kin, ServoDriver& servos)
    : kin_(kin), servos_(servos), speed_(cfg::DEFAULT_SPEED_MM_S) {}

double MotionController::smoothstep(double u) {
    u = clampd(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

void MotionController::apply(const JointAngles& q) {
    q_   = q;
    pos_ = kin_.forward(q);
    servos_.writeJoints(q);
}

void MotionController::begin() {
    JointAngles home;
    home.j1 = cfg::HOME_J1; home.j2 = cfg::HOME_J2; home.j3 = cfg::HOME_J3;
    apply(home);
    target_ = pos_;
    grip_ = grip_target_ = cfg::GRIP_OPEN;
    servos_.writeGripper(grip_);
    state_ = ArmState::Idle;
}

bool MotionController::acceptsMotion() const {
    return state_ == ArmState::Idle || state_ == ArmState::Moving;
}

// ---------------------------------------------------------------- starters ---
CmdResult MotionController::startLinear(const Vec3& goal, double speed, bool ramp) {
    JointAngles q_goal;
    const IkResult r = kin_.inverse(goal, q_goal);
    if (r != IkResult::Ok) return {false, ikToFault(r), ikToMsg(r)};

    const double dx = goal.x - pos_.x, dy = goal.y - pos_.y, dz = goal.z - pos_.z;
    const double len = sqrt(dx * dx + dy * dy + dz * dz);

    p0_ = pos_;
    target_ = goal;
    mode_ = Mode::Linear;
    ramp_ = ramp;
    duration_ms_ = maxd((ramp ? kProfilePeak : 1.0) * len / speed * 1000.0, cfg::CONTROL_PERIOD_MS);
    progress_ = 0.0;
    started_ = false;
    state_ = ArmState::Moving;
    return kOk;
}

CmdResult MotionController::startJoint(const JointAngles& q_goal) {
    if (!kin_.withinLimits(q_goal)) return {false, FaultCode::JointLimit, "target violates joint limits"};

    const double d = maxd(fabs(q_goal.j1 - q_.j1),
                     maxd(fabs(q_goal.j2 - q_.j2), fabs(q_goal.j3 - q_.j3)));
    q0_ = q_;
    q1_ = q_goal;
    ramp_ = true;
    target_ = kin_.forward(q_goal);
    mode_ = Mode::Joint;
    duration_ms_ = maxd(kProfilePeak * d / cfg::JOINT_SPEED_DEG_S * 1000.0, cfg::CONTROL_PERIOD_MS);
    progress_ = 0.0;
    started_ = false;
    state_ = ArmState::Moving;
    return kOk;
}

// ---------------------------------------------------------------- commands ---
CmdResult MotionController::moveLinear(const Vec3& target, double speed_mm_s) {
    if (!acceptsMotion()) return {false, FaultCode::None, "motion locked: RESET required"};
    const double v = speed_mm_s > 0 ? clampd(speed_mm_s, cfg::MIN_SPEED_MM_S, cfg::MAX_SPEED_MM_S)
                                     : speed_;
    return startLinear(target, v, true);
}

CmdResult MotionController::moveJointToPose(const Vec3& target) {
    if (!acceptsMotion()) return {false, FaultCode::None, "motion locked: RESET required"};
    JointAngles q;
    const IkResult r = kin_.inverse(target, q);
    if (r != IkResult::Ok) return {false, ikToFault(r), ikToMsg(r)};
    return startJoint(q);
}

CmdResult MotionController::moveJoints(const JointAngles& q) {
    if (!acceptsMotion()) return {false, FaultCode::None, "motion locked: RESET required"};
    return startJoint(q);
}

CmdResult MotionController::jog(const Vec3& d) {
    if (!acceptsMotion()) return {false, FaultCode::None, "motion locked: RESET required"};
    const double lim = cfg::JOG_MAX_STEP_MM;
    if (fabs(d.x) > lim || fabs(d.y) > lim || fabs(d.z) > lim)
        return {false, FaultCode::BadCommand, "jog step too large"};
    // Jog relative to the current setpoint (not the old goal) so repeated
    // jog packets never accumulate beyond what the operator sees.
    Vec3 goal;
    goal.x = pos_.x + d.x; goal.y = pos_.y + d.y; goal.z = pos_.z + d.z;
    return startLinear(goal, speed_, false);
}

CmdResult MotionController::setGripper(double deg) {
    if (!acceptsMotion()) return {false, FaultCode::None, "motion locked: RESET required"};
    grip_target_ = clampd(deg, cfg::GRIP_MIN, cfg::GRIP_MAX);
    return kOk;
}

CmdResult MotionController::setSpeed(double mm_s) {
    if (!(mm_s >= cfg::MIN_SPEED_MM_S && mm_s <= cfg::MAX_SPEED_MM_S))
        return {false, FaultCode::BadCommand, "speed out of range"};
    speed_ = mm_s;
    return kOk;
}

CmdResult MotionController::home() {
    JointAngles q;
    q.j1 = cfg::HOME_J1; q.j2 = cfg::HOME_J2; q.j3 = cfg::HOME_J3;
    return moveJoints(q);
}

CmdResult MotionController::stop() {
    mode_ = Mode::None;
    target_ = pos_;
    grip_target_ = grip_;
    progress_ = 1.0;
    if (state_ == ArmState::Moving) state_ = ArmState::Idle;
    return kOk;
}

CmdResult MotionController::emergencyStop() {
    stop();                       // freeze setpoint (servos keep holding torque)
    state_ = ArmState::EStop;
    return kOk;
}

CmdResult MotionController::reset() {
    if (state_ == ArmState::Fault || state_ == ArmState::EStop) {
        fault_ = FaultCode::None;
        state_ = ArmState::Idle;
    }
    return kOk;
}

void MotionController::raiseFault(FaultCode code) {
    stop();
    fault_ = code;
    if (state_ != ArmState::EStop) state_ = ArmState::Fault;
}

// ------------------------------------------------------------------ update ---
void MotionController::update(uint32_t now_ms) {
    const double dt_s = last_update_ms_ ? (now_ms - last_update_ms_) / 1000.0 : 0.0;
    last_update_ms_ = now_ms;

    // Gripper: rate limited, independent of the arm trajectory.
    if (acceptsMotion() && grip_ != grip_target_) {
        const double step = cfg::GRIP_SPEED_DEG_S * dt_s;
        const double err = grip_target_ - grip_;
        grip_ = fabs(err) <= step ? grip_target_ : grip_ + (err > 0 ? step : -step);
        servos_.writeGripper(grip_);
    }

    if (state_ != ArmState::Moving || mode_ == Mode::None) return;

    if (!started_) { t_start_ = now_ms; started_ = true; }
    const double u = (now_ms - t_start_) / duration_ms_;
    const double s = ramp_ ? smoothstep(u) : clampd(u, 0.0, 1.0);
    progress_ = clampd(u, 0.0, 1.0);

    if (mode_ == Mode::Linear) {
        Vec3 p;
        p.x = p0_.x + s * (target_.x - p0_.x);
        p.y = p0_.y + s * (target_.y - p0_.y);
        p.z = p0_.z + s * (target_.z - p0_.z);
        JointAngles q;
        const IkResult r = kin_.inverse(p, q);
        if (r != IkResult::Ok) { raiseFault(FaultCode::PathBlocked); return; }
        apply(q);
    } else {
        JointAngles q;
        q.j1 = q0_.j1 + s * (q1_.j1 - q0_.j1);
        q.j2 = q0_.j2 + s * (q1_.j2 - q0_.j2);
        q.j3 = q0_.j3 + s * (q1_.j3 - q0_.j3);
        apply(q);
    }

    if (u >= 1.0) {
        mode_ = Mode::None;
        progress_ = 1.0;
        state_ = ArmState::Idle;
    }
}
