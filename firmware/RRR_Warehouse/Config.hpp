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
constexpr const char* FIRMWARE_VERSION = "2.0.0";   // 2.x = micro-ROS

// --------------------------------------------------------------- geometry ---
constexpr double LINK_D1 = 40.0;   // base -> shoulder height
constexpr double LINK_A2 = 75.0;   // shoulder -> elbow
constexpr double LINK_A3 = 71.0;   // elbow -> end effector

// ---------------------------------------------------------------- joints ---
// Kinematic joint limits (deg).  theta2/theta3 are measured from vertical.
constexpr double J1_MIN = -90.0, J1_MAX = 90.0;
constexpr double J2_MIN = -90.0, J2_MAX = 90.0;
constexpr double J3_MIN = -90.0, J3_MAX = 90.0;

// Servo mapping:  servo_deg = offset + dir * joint_deg   (calibrated values)
constexpr double J1_OFFSET = 100.0; constexpr int J1_DIR = -1;
constexpr double J2_OFFSET =  85.0; constexpr int J2_DIR = +1;
constexpr double J3_OFFSET = 105.0; constexpr int J3_DIR = -1;

// Gripper servo (deg, direct)
constexpr double GRIP_MIN    = 0.0;
constexpr double GRIP_MAX    = 180.0;
constexpr double GRIP_OPEN   = 90.0;
constexpr double GRIP_CLOSED = 30.0;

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
constexpr uint32_t AGENT_RETRY_MS        = 1000;   // while waiting for the agent
constexpr int      ROS_TASK_CORE         = 0;      // motion control runs on core 1 (loop())
constexpr uint32_t ROS_TASK_STACK        = 16384;
constexpr uint32_t ROS_TASK_PRIORITY     = 2;

constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

// Host watchdog: if motion is running and no command/heartbeat (PING) arrives
// for this long, the arm stops (controlled stop) and latches HOST_TIMEOUT.
constexpr uint32_t HOST_WATCHDOG_MS = 1500;

}  // namespace cfg

#endif  // CONFIG_HPP
