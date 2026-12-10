// =============================================================================
//  MotionController.hpp — arm state machine + trajectory generation.
//
//  * Cartesian straight-line moves (MOVE / JOG) solve IK on every control
//    tick, so the TCP really follows a line.
//  * Joint moves (MOVEJ / JOINT / HOME) interpolate in joint space.
//  * Both use a smoothstep velocity profile (zero speed at start and end),
//    except JOG which runs at constant speed so that a stream of jog packets
//    (hold-to-jog on the HMI) gives a smooth continuous motion.
//  * The gripper is rate-limited independently and may move during a motion.
//  * Targets are validated before a move starts; if a straight line leaves the
//    workspace mid-way the arm holds and latches a PATH_BLOCKED fault.
// =============================================================================
#ifndef MOTION_CONTROLLER_HPP
#define MOTION_CONTROLLER_HPP

#include <stdint.h>
#include "Kinematics.hpp"
#include "ServoDriver.hpp"
#include "Types.hpp"

struct CmdResult {
    bool        ok;
    FaultCode   code;
    const char* msg;
};

class MotionController {
public:
    MotionController(Kinematics& kin, ServoDriver& servos);

    void begin();                       // drive to home pose, state -> Idle
    void update(uint32_t now_ms);       // call every CONTROL_PERIOD_MS

    // ---- commands (return ok=false + reason when rejected) ----
    CmdResult moveLinear(const Vec3& target, double speed_mm_s = -1.0);
    CmdResult moveJointToPose(const Vec3& target);
    CmdResult moveJoints(const JointAngles& q);
    CmdResult jog(const Vec3& delta);
    CmdResult setGripper(double deg);
    CmdResult setSpeed(double mm_s);
    CmdResult home();
    CmdResult stop();
    CmdResult emergencyStop();
    CmdResult reset();

    void raiseFault(FaultCode code);    // e.g. host watchdog

    // ---- status ----
    ArmState    state() const        { return state_; }
    FaultCode   fault() const        { return fault_; }
    Vec3        position() const     { return pos_; }      // current TCP setpoint
    Vec3        target() const       { return target_; }   // final goal of the move
    JointAngles joints() const       { return q_; }
    double      gripper() const      { return grip_; }
    double      gripperTarget() const{ return grip_target_; }
    double      speed() const        { return speed_; }
    double      progress() const     { return progress_; } // 0..1 of current move
    bool        acceptsMotion() const;

private:
    enum class Mode : uint8_t { None, Linear, Joint };

    CmdResult startLinear(const Vec3& target, double speed, bool ramp);
    CmdResult startJoint(const JointAngles& q_goal);
    void      apply(const JointAngles& q);
    static double smoothstep(double u);

    Kinematics&  kin_;
    ServoDriver& servos_;

    ArmState  state_ = ArmState::Boot;
    FaultCode fault_ = FaultCode::None;

    // current setpoint
    JointAngles q_;
    Vec3        pos_;
    double      grip_ = 0, grip_target_ = 0;
    double      speed_;

    // active trajectory
    Mode        mode_ = Mode::None;
    Vec3        p0_, target_;
    JointAngles q0_, q1_;
    uint32_t    t_start_ = 0;
    double      duration_ms_ = 0;
    double      progress_ = 1.0;
    bool        ramp_ = true;       // smoothstep (true) or constant velocity (jog)
    bool        started_ = false;   // t_start_ latched on first update()
    uint32_t    last_update_ms_ = 0;
};

#endif  // MOTION_CONTROLLER_HPP
