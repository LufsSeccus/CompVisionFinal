// =============================================================================
//  Mailbox.hpp — thread-safe exchange between the two FreeRTOS tasks:
//
//    core 1  loop()      : motion control (owner of MotionController)
//    core 0  ros task    : micro-ROS executor, publishers, subscribers
//
//  * commands  ros -> motion   (FreeRTOS queue of text lines)
//  * acks      motion -> ros   (FreeRTOS queue of JSON lines)
//  * snapshot  motion -> ros   (latest arm status, guarded by a spinlock)
//
//  The ROS task never touches the motion controller directly, so a slow or
//  lost Wi-Fi link can never block the control loop.
// =============================================================================
#ifndef MAILBOX_HPP
#define MAILBOX_HPP

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "Types.hpp"

struct ArmSnapshot {
    uint32_t    t_ms = 0;
    ArmState    state = ArmState::Boot;
    FaultCode   fault = FaultCode::None;
    Vec3        pos;
    Vec3        tgt;
    JointAngles q;
    double      servo[4] = {0, 0, 0, 0};
    double      grip = 0;
    double      speed = 0;
    double      progress = 1;
    int         rssi = 0;
};

class Mailbox {
public:
    static constexpr size_t kLineLen = 128;

    void begin();

    // ros -> motion
    bool pushCommand(const char* line);              // false if queue full
    bool popCommand(char (&out)[kLineLen]);

    // motion -> ros
    bool pushAck(const char* json);
    bool popAck(char (&out)[kLineLen * 2]);

    void        writeSnapshot(const ArmSnapshot& s);
    ArmSnapshot readSnapshot();

    void setAgentConnected(bool c) { agent_connected_ = c; }
    bool agentConnected() const    { return agent_connected_; }

private:
    QueueHandle_t    cmd_q_ = nullptr;
    QueueHandle_t    ack_q_ = nullptr;
    portMUX_TYPE     mux_ = portMUX_INITIALIZER_UNLOCKED;
    ArmSnapshot      snap_;
    volatile bool    agent_connected_ = false;
};

#endif  // MAILBOX_HPP
