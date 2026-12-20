// =============================================================================
//  RosInterface.hpp — the ESP32's ROS 2 node (micro-ROS over Wi-Fi UDP).
//
//  Node: /rrr_arm/rrr_arm_controller
//
//  Publishes (best effort, 20 Hz)
//    /rrr_arm/joint_states    sensor_msgs/JointState   j1 j2 j3 [rad], gripper [rad]
//    /rrr_arm/tcp_pose        geometry_msgs/PointStamped  TCP in base_link [m]
//    /rrr_arm/status          std_msgs/String  JSON: state, fault, tgt[mm], servo, ...
//  Publishes (reliable)
//    /rrr_arm/command_result  std_msgs/String  JSON ack for every command
//  Subscribes (reliable)
//    /rrr_arm/command         std_msgs/String  text command, e.g. "MOVE 120 0 60"
//                                              (mm / deg, see CommandParser.hpp)
//    /rrr_arm/goal_pose       geometry_msgs/Point  straight-line move target [m]
//
//  Runs in its own FreeRTOS task on core 0 with the standard micro-ROS
//  agent state machine: WAITING -> AVAILABLE -> CONNECTED -> DISCONNECTED.
// =============================================================================
#ifndef ROS_INTERFACE_HPP
#define ROS_INTERFACE_HPP

#include "Mailbox.hpp"

class RosInterface {
public:
    // Registers the UDP transport and starts the task. agent_ip as "a.b.c.d",
    // or "auto" to look for the agent on the network (AgentSearch.hpp).
    void begin(Mailbox& mailbox, const char* agent_ip, uint16_t agent_port);

    // Keeps the radio free for a firmware update; the agent sees the arm as gone meanwhile.
    void pause(bool on) { paused_ = on; }

private:
    volatile bool paused_ = false;
    static void taskEntry(void* arg);
    void run();
};

#endif  // ROS_INTERFACE_HPP
