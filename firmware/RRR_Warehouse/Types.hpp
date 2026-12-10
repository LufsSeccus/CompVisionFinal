// =============================================================================
//  Types.hpp — plain data types shared by all modules (no Arduino dependency).
// =============================================================================
#ifndef TYPES_HPP
#define TYPES_HPP

#include <stdint.h>

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Joint angles in degrees (kinematic convention, not servo convention)
struct JointAngles {
    double j1 = 0.0;   // base yaw
    double j2 = 0.0;   // shoulder pitch, 0 = vertical
    double j3 = 0.0;   // elbow pitch, relative to link 2
};

enum class ElbowConfig : uint8_t { Up, Down };

enum class IkResult : uint8_t {
    Ok,
    OutOfReach,     // target farther/closer than the links can reach
    JointLimit,     // reachable, but a joint would exceed its limit
    Invalid         // NaN / non-finite input
};

// Operating state of the arm (shown on the HMI header)
enum class ArmState : uint8_t {
    Boot,
    Idle,       // powered, holding position, ready for commands
    Moving,     // executing a trajectory
    Fault,      // stopped because of an error, needs RESET
    EStop       // emergency stop latched, needs RESET
};

// Fault / alarm codes reported to the HMI
enum class FaultCode : uint8_t {
    None = 0,
    Unreachable,     // commanded target outside the workspace
    JointLimit,      // commanded target violates joint limits
    PathBlocked,     // linear path left the workspace mid-move
    HostTimeout,     // host stopped sending while moving
    BadCommand       // malformed command (warning only, no stop)
};

const char* toString(ArmState s);
const char* toString(FaultCode f);
const char* toString(IkResult r);

#endif  // TYPES_HPP
