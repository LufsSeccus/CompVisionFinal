#include "Telemetry.hpp"

#include <stdio.h>
#include "Config.hpp"

namespace telemetry {

int buildStatus(char* out, size_t len, const ArmSnapshot& s) {
    return snprintf(out, len,
        "{\"state\":\"%s\",\"fault\":\"%s\",\"tgt\":[%.2f,%.2f,%.2f],"
        "\"servo\":[%.1f,%.1f,%.1f,%.1f],\"grip\":%.1f,\"speed\":%.1f,\"prog\":%.3f,"
        "\"rssi\":%d,\"t\":%lu,\"fw\":\"%s\"}",
        toString(s.state), toString(s.fault), s.tgt.x, s.tgt.y, s.tgt.z,
        s.servo[0], s.servo[1], s.servo[2], s.servo[3],
        s.grip, s.speed, s.progress, s.rssi,
        static_cast<unsigned long>(s.t_ms), cfg::FIRMWARE_VERSION);
}

int buildAck(char* out, size_t len, const char* cmd, const CmdResult& r) {
    return snprintf(out, len, "{\"cmd\":\"%s\",\"ok\":%s,\"code\":\"%s\",\"msg\":\"%s\"}",
                    cmd, r.ok ? "true" : "false", toString(r.code), r.msg);
}

int buildError(char* out, size_t len, const char* msg) {
    return snprintf(out, len,
                    "{\"cmd\":\"?\",\"ok\":false,\"code\":\"BAD_COMMAND\",\"msg\":\"%s\"}", msg);
}

}  // namespace telemetry
