// =============================================================================
//  Config.hpp — every tunable constant of the RRR arm firmware lives here.
//  Units: lengths in mm, angles in degrees, time in ms unless stated otherwise.
// =============================================================================
#ifndef CONFIG_HPP
#define CONFIG_HPP

#include <stddef.h>
#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------- identity ---
constexpr const char* DEVICE_NAME      = "rrr-arm";      // Wi-Fi hostname
constexpr const char* FIRMWARE_VERSION = "2.1.10";   // 2.1: own Wi-Fi, updates over Wi-Fi

// --------------------------------------------------------------- geometry ---
// base_link: on the base axis, z = 0 at the TABLE surface (the robot stands on a platform).
// The TCP is the point midway between the gripper's jaw tips. The jaws are parallel to the
// forearm (no wrist) and sit on top of it when the forearm is horizontal.
// Lengths measured 2026-12-20. At HOME they put the tips 167 mm above the table.
// Keep in step with rrr_arm_hmi/config.py and rrr_vision/table_map.py (ARM_*).
constexpr double PLATFORM_H = 40.0;   // table -> underside of the robot base
constexpr double SHOULDER_H = 42.0;   // underside of the robot base -> shoulder axis
// 78, not the 71 measured by hand: both arm checks put the X marks on the forearm 6-7 mm further out,
// and hovering over 3 labels put the jaws 7.6 mm too far on average (2026-12-27).
constexpr double FOREARM    = 78.0;   // elbow -> gripper mount
constexpr double GRIPPER    = 60.0;   // gripper mount -> jaw tips
constexpr double TOOL_RISE  = 20.0;   // forearm line -> jaws, perpendicular, on top (-J3 side)
constexpr double LINK_D1 = PLATFORM_H + SHOULDER_H;   // table -> shoulder
constexpr double LINK_A2 = 75.0;                      // shoulder -> elbow
constexpr double LINK_A3 = FOREARM + GRIPPER;         // elbow -> jaw tips, along the forearm

// ---------------------------------------------------------------- joints ---
// Joint angles (deg).  theta2/theta3 are measured from vertical: J2 = J3 = 0 is the arm
// pointing straight up; +J2 leans the upper arm forward, +J3 folds the forearm forward/down.
//
// Servo mapping:  servo_deg = offset + dir * gain * joint_deg   (gain 1 except J1, see there)
// Servo horns are mounted so that straight up = about servo 0 deg (J2) / 180 deg (J3, mirrored). The whole servo
// travel then goes to the useful side (lean forward, fold down) instead of half of it being
// spent on leaning backwards: with 0 = servo 90 the elbow could bend only 90 deg, so the tip
// could not get closer than ~100 mm to the shoulder and most of the table was unreachable.
// If a servo turns the wrong way at +joint, mount it so that straight up = servo 180 and use
// offset 180, dir -1 (the limits below stay the same).
// J1: photo from above, servo 1 at 90: the arm pointed 2 deg to its right of the base's centre line.
// +J1 = left. The calibration points showed that a growing servo angle turns left, so dir is +1.
// Arm check 2026-12-27 (camera on the X marks, 23 poses at J1 -30..+30): the base turned only
// 0.707 deg per commanded deg (+-0.012), centred 4.8 deg to the right: errors up to 35 mm, 3.3 mm
// rms once that is modelled. So servo = 92 + 1.414 * (J1 + 4.78) = 98.8 + 1.414 * J1.
constexpr double J1_OFFSET = 98.8; constexpr int J1_DIR = +1; constexpr double J1_GAIN = 1.414;
// Measured 2026-12-20 on a side photo with servo 2 at 0 and servo 3 at 180, after remounting both
// horns: upper arm 19 (+-2) deg forward of vertical, last link in line with it (within 2-3 deg).
// Arm checks 2026-12-27 (twice, camera on the X marks): the upper arm is 5.4 deg (+-1.7) further
// forward than that, so servo 2 = -24.4 + J2.
constexpr double J2_OFFSET = -24.4; constexpr int J2_DIR = +1;
constexpr double J3_OFFSET = 180.0; constexpr int J3_DIR = -1;   // elbow servo turns the other way

// Joint limits (deg): inside the servo travel, and short of the links hitting each other
// (J3 150: forearm folded back to 30 deg from the upper arm) or the table (J2 120).
constexpr double J1_MIN = -57.0, J1_MAX =  57.0;   // the servo's 0..180 at gain 1.414 (was -90..88)
constexpr double J2_MIN =  25.0, J2_MAX = 120.0;   // 24.4 = servo 2 at 0
constexpr double J3_MIN =   0.0, J3_MAX = 150.0;

constexpr bool inServoRange(double off, int dir, double lo, double hi, double gain = 1.0) {
    return off + dir * gain * lo >= 0.0 && off + dir * gain * lo <= 180.0 &&
           off + dir * gain * hi >= 0.0 && off + dir * gain * hi <= 180.0;
}
static_assert(inServoRange(J1_OFFSET, J1_DIR, J1_MIN, J1_MAX, J1_GAIN), "J1 limits outside servo travel");
static_assert(inServoRange(J2_OFFSET, J2_DIR, J2_MIN, J2_MAX), "J2 limits outside servo travel");
static_assert(inServoRange(J3_OFFSET, J3_DIR, J3_MIN, J3_MAX), "J3 limits outside servo travel");

// Gripper servo (deg, direct; smaller = more closed).
// A hobby servo that is told to go further than the jaws can (jaws touching, or squeezing a
// block) stalls at full current and burns out - CLOSED at 30 deg did exactly that. So:
//   GRIP_MIN    = lowest angle any command can reach. 0 = no protection: the angle that just grips
//                 a block is chosen in the HMI (SAVE AS CLOSE), in small steps.
//   GRIP_CLOSED = a few degrees past touching a 20 mm block: enough grip, small stall.
// Measure both with the HMI slider (SET) and update them together with rrr_arm_hmi/config.py.
constexpr double GRIP_MIN    = 0.0;    // 50 was not closed enough to grip
constexpr double GRIP_MAX    = 180.0;
constexpr double GRIP_OPEN   = 140.0;  // was 90: too narrow for the 20 mm blocks
constexpr double GRIP_CLOSED = 50.0;   // for GRIP CLOSE typed over USB; the HMI sends its own angle
static_assert(GRIP_MIN <= GRIP_CLOSED && GRIP_CLOSED < GRIP_OPEN && GRIP_OPEN <= GRIP_MAX,
              "gripper angles out of order");

// Home pose (joint space)
constexpr double HOME_J1 = 0.0, HOME_J2 = 30.0, HOME_J3 = 60.0;

// ---------------------------------------------------------------- servo HW ---
constexpr int PIN_J1      = 5;
constexpr int PIN_J2      = 16;
constexpr int PIN_J3      = 17;
constexpr int PIN_GRIPPER = 18;

constexpr uint32_t SERVO_PWM_HZ   = 50;
constexpr uint8_t  SERVO_PWM_BITS = 14;
constexpr uint16_t SERVO_MIN_US   = 500;    // pulse at 0 deg
constexpr uint16_t SERVO_MAX_US   = 2400;   // pulse at 180 deg

// ---------------------------------------------------------------- motion ---
constexpr uint32_t CONTROL_PERIOD_MS   = 20;     // 50 Hz motion loop
constexpr double   DEFAULT_SPEED_MM_S  = 40.0;   // linear TCP speed
constexpr double   MAX_SPEED_MM_S      = 120.0;
constexpr double   MIN_SPEED_MM_S      = 2.0;
constexpr double   JOINT_SPEED_DEG_S   = 60.0;   // joint-space moves / homing
constexpr double   GRIP_SPEED_DEG_S    = 120.0;
constexpr double   JOG_MAX_STEP_MM     = 10.0;   // largest single JOG increment

// -------------------------------------------------------------- micro-ROS ---
// The ESP32 is a ROS 2 node through micro-ROS: it talks UDP to a
// micro-ROS agent running on the PC (ros2 run micro_ros_agent micro_ros_agent udp4 -p 8888).
constexpr const char* ROS_NODE_NAME   = "rrr_arm_controller";
constexpr const char* ROS_NAMESPACE   = "rrr_arm";        // topics: /rrr_arm/...
constexpr const char* ROS_BASE_FRAME  = "base_link";
constexpr size_t      ROS_DOMAIN_ID   = 0;                // must match ROS_DOMAIN_ID on the PC
constexpr uint16_t    AGENT_PORT      = 8888;

constexpr uint32_t ROS_PUBLISH_PERIOD_MS = 50;     // 20 Hz joint_states / tcp_pose / status
constexpr uint32_t AGENT_PING_PERIOD_MS  = 500;    // connection supervision
constexpr uint32_t AGENT_QUIET_MS        = 1500;   // ping only when the PC has been silent this long
constexpr uint32_t AGENT_RETRY_MS        = 1000;   // while waiting for the agent
constexpr uint32_t AGENT_SEARCH_WAIT_MS  = 150;    // per address with AGENT_IP "auto"
constexpr int      ROS_TASK_CORE         = 0;      // motion control runs on core 1 (loop())
constexpr uint32_t ROS_TASK_STACK        = 16384;
constexpr uint32_t ROS_TASK_PRIORITY     = 2;

constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

// The arm's own network (OWN_WIFI 1 in Secrets.hpp). tools/arm.sh gives the PC OWN_PC_IP.
constexpr const char* OWN_IP          = "192.168.4.1";
constexpr const char* OWN_PC_IP       = "192.168.4.100";   // outside the addresses the ESP32 hands out
constexpr int         OWN_CHANNEL     = 6;
constexpr int         OWN_MAX_CLIENTS = 3;                 // PC, phone, one spare

// Host watchdog: if motion is running and no command/heartbeat (PING) arrives
// for this long, the arm stops (controlled stop) and latches HOST_TIMEOUT.
constexpr uint32_t HOST_WATCHDOG_MS = 1500;

}  // namespace cfg

#endif  // CONFIG_HPP
