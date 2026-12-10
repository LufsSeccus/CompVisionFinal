// =============================================================================
//  Application.hpp — owns every module and wires them together.
//
//  loop() (core 1): commands from the mailbox / serial -> MotionController,
//                   50 Hz motion update, host watchdog, status snapshot.
//  RosInterface (core 0): micro-ROS node, see RosInterface.hpp.
// =============================================================================
#ifndef APPLICATION_HPP
#define APPLICATION_HPP

#include "CommandParser.hpp"
#include "Kinematics.hpp"
#include "Mailbox.hpp"
#include "MotionController.hpp"
#include "RosInterface.hpp"
#include "SerialConsole.hpp"
#include "ServoDriver.hpp"
#include "WifiService.hpp"

class Application {
public:
    Application();

    void begin(const char* ssid, const char* password, const char* agent_ip);
    void loop();

private:
    enum class Source : uint8_t { Ros, Serial };

    static void onSerialLine(const char* line, void* ctx);
    void handleLine(const char* line, Source src);
    CmdResult execute(const Command& cmd);
    void publishSnapshot(uint32_t now_ms);

    Kinematics       kin_;
    ServoDriver      servos_;
    MotionController motion_;
    WifiService      wifi_;
    Mailbox          mailbox_;
    RosInterface     ros_;
    SerialConsole    console_;

    uint32_t last_control_ms_ = 0;
    uint32_t last_host_rx_ms_ = 0;
    bool     agent_was_connected_ = false;
};

#endif  // APPLICATION_HPP
