// =============================================================================
//  MicroRosClock.cpp — the clock the prebuilt micro-ROS library uses.
//
//  libmicroros.a was built with GCC 8.4, where time_t has 4 bytes; the ESP32 core 3.x has 8.
//  Its own versions of these functions hand clock_gettime() a struct that is too small: they
//  read part of the seconds as the nanoseconds, so time moved in steps of one second (every
//  "wait 1 ms" lasted up to 1 s, /status came at 1 Hz), and memory next to it was overwritten.
//
//  The linker takes these definitions first and leaves the library's out. With a core 2.x
//  (4-byte time_t) they are not needed, but do no harm.
// =============================================================================
#include <micro_ros_arduino.h>   // makes Arduino find the library, whose headers follow

#include <esp_timer.h>
#include <rcutils/time.h>

namespace {
inline int64_t nanosSinceBoot() { return esp_timer_get_time() * 1000LL; }
}  // namespace

extern "C" {

int64_t uxr_nanos(void)  { return nanosSinceBoot(); }
int64_t uxr_millis(void) { return esp_timer_get_time() / 1000LL; }

// Real (wall clock) time comes from the agent: rmw_uros_epoch_nanos() in RosInterface.cpp.
rcutils_ret_t rcutils_system_time_now(rcutils_time_point_value_t* now) {
    if (!now) return RCUTILS_RET_INVALID_ARGUMENT;
    *now = nanosSinceBoot();
    return RCUTILS_RET_OK;
}
rcutils_ret_t rcutils_steady_time_now(rcutils_time_point_value_t* now)     { return rcutils_system_time_now(now); }
rcutils_ret_t rcutils_raw_steady_time_now(rcutils_time_point_value_t* now) { return rcutils_system_time_now(now); }

}  // extern "C"
