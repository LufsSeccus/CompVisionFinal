// =============================================================================
//  RRR_Warehouse — ESP32 firmware for the RRR arm + gripper
//  (Smart Warehouse / ArUco project, Computer Vision course).
//
//  The ESP32 is a ROS 2 node (/rrr_arm/rrr_arm_controller) through micro-ROS
//  over Wi-Fi.  Inverse kinematics + servo control run on core 1, the
//  micro-ROS task on core 0.  All logic lives in the module files.
//
//  Needs the micro_ros_arduino library (jazzy) — see README.md.
//  Wi-Fi / agent address: copy Secrets.hpp.example -> Secrets.hpp.
// =============================================================================
#include <Arduino.h>
#include "Application.hpp"

#if __has_include("Secrets.hpp")
#include "Secrets.hpp"
#else
#error "Secrets.hpp missing: copy Secrets.hpp.example to Secrets.hpp and set WIFI_SSID, WIFI_PASSWORD, AGENT_IP"
#endif

static Application app;

void setup() {
    Serial.begin(115200);
    delay(200);
    app.begin(WIFI_SSID, WIFI_PASSWORD, AGENT_IP);
}

void loop() {
    app.loop();
}
