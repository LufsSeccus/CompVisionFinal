// =============================================================================
//  RRR_Warehouse — ESP32 firmware for the RRR arm + gripper
//  (Smart Warehouse / ArUco project, Computer Vision course).
//
//  The ESP32 is a ROS 2 node (/rrr_arm/rrr_arm_controller) through micro-ROS
//  over Wi-Fi.  Inverse kinematics + servo control run on core 1, the
//  micro-ROS task on core 0.  All logic lives in the module files.
//
//  Needs the micro_ros_arduino library (jazzy) — see README.md.
//  Wi-Fi, agent address, passwords: copy Secrets.hpp.example -> Secrets.hpp.
// =============================================================================
#include <Arduino.h>
#include "Application.hpp"
#include "Config.hpp"

#if __has_include("Secrets.hpp")
#include "Secrets.hpp"
#else
#error "Secrets.hpp missing: copy Secrets.hpp.example to Secrets.hpp and set WIFI_SSID, WIFI_PASSWORD, AGENT_IP"
#endif

// Older Secrets.hpp files do not have these
#ifndef OWN_WIFI
#define OWN_WIFI 0
#endif
#ifndef OWN_WIFI_SSID
#define OWN_WIFI_SSID "RRR-ARM"
#endif
#ifndef OWN_WIFI_PASSWORD
#define OWN_WIFI_PASSWORD ""
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif

static Application app;

void setup() {
    Serial.begin(115200);
    delay(200);
#if OWN_WIFI
    app.begin({true, OWN_WIFI_SSID, OWN_WIFI_PASSWORD, cfg::OWN_PC_IP, OTA_PASSWORD});
#else
    app.begin({false, WIFI_SSID, WIFI_PASSWORD, AGENT_IP, OTA_PASSWORD});
#endif
}

void loop() {
    app.loop();
}
