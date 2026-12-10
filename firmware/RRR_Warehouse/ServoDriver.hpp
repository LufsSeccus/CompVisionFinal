// =============================================================================
//  ServoDriver.hpp — drives the 4 hobby servos through the ESP32 LEDC
//  peripheral (no external servo library) and converts kinematic joint
//  angles into calibrated servo angles.
// =============================================================================
#ifndef SERVO_DRIVER_HPP
#define SERVO_DRIVER_HPP

#include <stdint.h>
#include "Types.hpp"

class ServoDriver {
public:
    enum Channel : uint8_t { J1 = 0, J2, J3, GRIPPER, COUNT };

    void begin();

    // Writes the three arm joints (kinematic degrees) and caches them.
    void writeJoints(const JointAngles& q);
    // Gripper servo angle in degrees (0..180).
    void writeGripper(double deg);

    // Last commanded servo angles (servo convention, 0..180) for telemetry.
    double servoDeg(Channel ch) const { return servo_deg_[ch]; }

    // Kinematic joint angle -> servo angle (offset + direction, clamped).
    static double jointToServo(Channel ch, double joint_deg);

private:
    void writeServoDeg(Channel ch, double servo_deg);

    uint8_t pins_[COUNT] = {0, 0, 0, 0};
    double  servo_deg_[COUNT] = {0, 0, 0, 0};
    bool    attached_ = false;
};

#endif  // SERVO_DRIVER_HPP
