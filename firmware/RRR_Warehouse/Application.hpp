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
#include "OtaService.hpp"
#include "RosInterface.hpp"
#include "SerialConsole.hpp"
#include "ServoDriver.hpp"
#include "WifiService.hpp"

struct NetworkSettings {
    bool        own_network;      // true: the arm is the access point, false: join ssid
    const char* ssid;             // of the own network or of the one to join
    const char* password;
    const char* agent_ip;         // PC with the micro-ROS agent
    const char* ota_password;     // "" = no updates over Wi-Fi
};

class Application {
public:
    Application();

    void begin(const NetworkSettings& net);
    void loop();

private:
    enum class Source : uint8_t { Ros, Serial };

    static void onSerialLine(const char* line, void* ctx);
    static void onUpdateStart(void* ctx);
    static void onUpdateFailed(void* ctx);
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
    OtaService       ota_;

    uint32_t last_control_ms_ = 0;
    uint32_t last_host_rx_ms_ = 0;
    bool     agent_was_connected_ = false;
    bool     moved_by_serial_ = false;   // the last command came over USB, not from ROS
};

#endif  // APPLICATION_HPP
