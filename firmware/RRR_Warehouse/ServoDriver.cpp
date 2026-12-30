#include "ServoDriver.hpp"

#include <Arduino.h>
#include "Config.hpp"

namespace {
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

constexpr double kPeriodUs = 1000000.0 / cfg::SERVO_PWM_HZ;
constexpr uint32_t kMaxDuty = (1u << cfg::SERVO_PWM_BITS) - 1;
}  // namespace

void ServoDriver::begin() {
    pins_[J1]      = cfg::PIN_J1;
    pins_[J2]      = cfg::PIN_J2;
    pins_[J3]      = cfg::PIN_J3;
    pins_[GRIPPER] = cfg::PIN_GRIPPER;

    for (uint8_t i = 0; i < COUNT; ++i) {
        // Arduino-ESP32 core 3.x API: channel is picked automatically.
        ledcAttach(pins_[i], cfg::SERVO_PWM_HZ, cfg::SERVO_PWM_BITS);
    }
    attached_ = true;
}

double ServoDriver::jointToServo(Channel ch, double joint_deg) {
    double s = 90.0;
    switch (ch) {
        case J1: s = cfg::J1_OFFSET + cfg::J1_DIR * cfg::J1_GAIN * joint_deg; break;
        case J2: s = cfg::J2_OFFSET + cfg::J2_DIR * joint_deg; break;
        case J3: s = cfg::J3_OFFSET + cfg::J3_DIR * joint_deg; break;
        default: s = joint_deg; break;
    }
    return clampd(s, 0.0, 180.0);
}

void ServoDriver::writeServoDeg(Channel ch, double servo_deg) {
    servo_deg = clampd(servo_deg, 0.0, 180.0);
    servo_deg_[ch] = servo_deg;
    if (!attached_) return;

    const double us = cfg::SERVO_MIN_US +
                      (cfg::SERVO_MAX_US - cfg::SERVO_MIN_US) * (servo_deg / 180.0);
    const uint32_t duty = static_cast<uint32_t>(us / kPeriodUs * kMaxDuty + 0.5);
    ledcWrite(pins_[ch], duty);
}

void ServoDriver::writeJoints(const JointAngles& q) {
    writeServoDeg(J1, jointToServo(J1, q.j1));
    writeServoDeg(J2, jointToServo(J2, q.j2));
    writeServoDeg(J3, jointToServo(J3, q.j3));
}

void ServoDriver::writeGripper(double deg) {
    writeServoDeg(GRIPPER, clampd(deg, cfg::GRIP_MIN, cfg::GRIP_MAX));
}
