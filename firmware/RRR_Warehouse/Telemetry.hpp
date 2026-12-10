// =============================================================================
//  Telemetry.hpp — JSON payloads of the std_msgs/String topics.
//
//  /rrr_arm/status          {"state":"IDLE","fault":"NONE","tgt":[x,y,z],
//                            "servo":[s1,s2,s3,sg],"grip":deg,"speed":mm_s,
//                            "prog":0..1,"rssi":dBm,"t":ms,"fw":"2.0.0"}
//  /rrr_arm/command_result  {"cmd":"MOVE","ok":true,"code":"NONE","msg":"ok"}
//
//  Pose data (TCP, joints) goes on the typed topics tcp_pose / joint_states.
// =============================================================================
#ifndef TELEMETRY_HPP
#define TELEMETRY_HPP

#include <stddef.h>
#include "Mailbox.hpp"
#include "MotionController.hpp"

namespace telemetry {

int buildStatus(char* out, size_t len, const ArmSnapshot& s);
int buildAck(char* out, size_t len, const char* cmd, const CmdResult& r);
int buildError(char* out, size_t len, const char* msg);

}  // namespace telemetry

#endif  // TELEMETRY_HPP
