#include "Application.hpp"

#include <Arduino.h>
#include "Config.hpp"
#include "Telemetry.hpp"

namespace {
const JointLimits kLimits = {
    {cfg::J1_MIN, cfg::J2_MIN, cfg::J3_MIN},
    {cfg::J1_MAX, cfg::J2_MAX, cfg::J3_MAX},
};
}  // namespace

Application::Application()
    : kin_(cfg::LINK_D1, cfg::LINK_A2, cfg::LINK_A3, cfg::TOOL_RISE, kLimits),
      motion_(kin_, servos_) {}

void Application::begin(const NetworkSettings& net) {
    Serial.printf("\n[BOOT] %s fw %s\n", cfg::DEVICE_NAME, cfg::FIRMWARE_VERSION);

    servos_.begin();
    motion_.begin();             // goes to home pose immediately
    const Vec3 p = motion_.position();
    Serial.printf("[BOOT] home TCP = (%.1f, %.1f, %.1f) mm\n", p.x, p.y, p.z);

    mailbox_.begin();
    publishSnapshot(millis());
    console_.begin(&Application::onSerialLine, this);

    if (net.own_network) wifi_.beginOwnNetwork(net.ssid, net.password);
    else                 wifi_.join(net.ssid, net.password);   // auto-reconnects if this times out
    ota_.begin(net.ota_password, &Application::onUpdateStart, &Application::onUpdateFailed, this);
    ros_.begin(mailbox_, net.agent_ip, cfg::AGENT_PORT);
    Serial.println("[BOOT] ready (commands also accepted on this serial port)");
}

void Application::loop() {
    const uint32_t now = millis();

    // 1. Commands: ROS topic (via mailbox) and USB serial.
    char line[Mailbox::kLineLen];
    while (mailbox_.popCommand(line)) handleLine(line, Source::Ros);
    console_.poll(now);

    // 2. Safety supervision: never keep moving when nobody is watching. Not for commands typed
    //    over USB: a person at the cable sends no heartbeat, and the move would stop after 1.5 s.
    const bool agent = mailbox_.agentConnected();
    if (!moved_by_serial_ && agent_was_connected_ && !agent && motion_.state() == ArmState::Moving) {
        motion_.raiseFault(FaultCode::HostTimeout);
        Serial.println("[SAFE] micro-ROS agent lost -> stop");
    }
    agent_was_connected_ = agent;
    if (!moved_by_serial_ && motion_.state() == ArmState::Moving && now - last_host_rx_ms_ > cfg::HOST_WATCHDOG_MS) {
        motion_.raiseFault(FaultCode::HostTimeout);
        Serial.println("[SAFE] host watchdog expired -> stop");
    }

    // 3. Motion control at a fixed rate.
    if (now - last_control_ms_ >= cfg::CONTROL_PERIOD_MS) {
        last_control_ms_ = now;
        motion_.update(now);
        publishSnapshot(now);
    }

    // 4. Firmware update over Wi-Fi: only while standing still, as it blocks this loop.
    if (motion_.state() != ArmState::Moving) ota_.poll();
    delay(1);   // yield (lets the idle task feed the watchdog)
}

void Application::publishSnapshot(uint32_t now_ms) {
    ArmSnapshot s;
    s.t_ms = now_ms;
    s.state = motion_.state();
    s.fault = motion_.fault();
    s.pos = motion_.position();
    s.tgt = motion_.target();
    s.q = motion_.joints();
    for (int i = 0; i < 4; ++i) s.servo[i] = servos_.servoDeg(static_cast<ServoDriver::Channel>(i));
    s.grip = motion_.gripper();
    s.speed = motion_.speed();
    s.progress = motion_.progress();
    s.rssi = wifi_.rssi();
    mailbox_.writeSnapshot(s);
}

// The servos hold their position; E-STOP keeps the HMI from sending moves during the update.
void Application::onUpdateStart(void* ctx) {
    auto* self = static_cast<Application*>(ctx);
    self->motion_.emergencyStop();
    self->publishSnapshot(millis());
    delay(150);                          // let the ROS task send that state
    self->ros_.pause(true);
}

void Application::onUpdateFailed(void* ctx) { static_cast<Application*>(ctx)->ros_.pause(false); }

void Application::onSerialLine(const char* line, void* ctx) {
    static_cast<Application*>(ctx)->handleLine(line, Source::Serial);
}

void Application::handleLine(const char* line, Source src) {
    last_host_rx_ms_ = millis();

    char buf[Mailbox::kLineLen * 2];
    char err[48];
    Command cmd;

    if (!CommandParser::parse(line, cmd, err, sizeof(err))) {
        telemetry::buildError(buf, sizeof(buf), err);
    } else if (cmd.type == CmdType::Ping) {
        return;                                   // heartbeat only, no ack
    } else {
        moved_by_serial_ = src == Source::Serial;
        const CmdResult r = execute(cmd);
        telemetry::buildAck(buf, sizeof(buf), CommandParser::name(cmd.type), r);
    }

    if (src == Source::Ros) mailbox_.pushAck(buf);
    else                    Serial.println(buf);
}

CmdResult Application::execute(const Command& c) {
    Vec3 v;
    v.x = c.a[0]; v.y = c.a[1]; v.z = c.a[2];

    switch (c.type) {
        case CmdType::Move:   return motion_.moveLinear(v, c.argc >= 4 ? c.a[3] : -1.0);
        case CmdType::MoveJ:  return motion_.moveJointToPose(v);
        case CmdType::Jog:    return motion_.jog(v);
        case CmdType::Joint: {
            JointAngles q;
            q.j1 = c.a[0]; q.j2 = c.a[1]; q.j3 = c.a[2];
            return motion_.moveJoints(q);
        }
        case CmdType::Grip:   return motion_.setGripper(c.a[0]);
        case CmdType::Speed:  return motion_.setSpeed(c.a[0]);
        case CmdType::Home:   return motion_.home();
        case CmdType::Stop:   return motion_.stop();
        case CmdType::EStop:
            Serial.println("[SAFE] E-STOP");
            return motion_.emergencyStop();
        case CmdType::Reset:  return motion_.reset();
        case CmdType::Status:                     // status is streamed anyway
        case CmdType::Ping:   break;
    }
    return {true, FaultCode::None, "ok"};
}
