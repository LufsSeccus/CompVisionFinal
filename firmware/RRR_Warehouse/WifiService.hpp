// =============================================================================
//  WifiService.hpp — joins the Wi-Fi network (station mode) that the PC with
//  the micro-ROS agent is on. Reconnects automatically if the link drops.
// =============================================================================
#ifndef WIFI_SERVICE_HPP
#define WIFI_SERVICE_HPP

#include <Arduino.h>

class WifiService {
public:
    // Blocks until connected or WIFI_CONNECT_TIMEOUT_MS. Returns true on success.
    bool begin(const char* ssid, const char* password);

    bool      isConnected() const;
    IPAddress ip() const;
    int       rssi() const;   // 0 when not connected
};

#endif  // WIFI_SERVICE_HPP
