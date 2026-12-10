#include "Types.hpp"

const char* toString(ArmState s) {
    switch (s) {
        case ArmState::Boot:   return "BOOT";
        case ArmState::Idle:   return "IDLE";
        case ArmState::Moving: return "MOVING";
        case ArmState::Fault:  return "FAULT";
        case ArmState::EStop:  return "ESTOP";
    }
    return "UNKNOWN";
}

const char* toString(FaultCode f) {
    switch (f) {
        case FaultCode::None:        return "NONE";
        case FaultCode::Unreachable: return "UNREACHABLE";
        case FaultCode::JointLimit:  return "JOINT_LIMIT";
        case FaultCode::PathBlocked: return "PATH_BLOCKED";
        case FaultCode::HostTimeout: return "HOST_TIMEOUT";
        case FaultCode::BadCommand:  return "BAD_COMMAND";
    }
    return "UNKNOWN";
}

const char* toString(IkResult r) {
    switch (r) {
        case IkResult::Ok:         return "OK";
        case IkResult::OutOfReach: return "OUT_OF_REACH";
        case IkResult::JointLimit: return "JOINT_LIMIT";
        case IkResult::Invalid:    return "INVALID";
    }
    return "UNKNOWN";
}
