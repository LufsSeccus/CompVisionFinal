// =============================================================================
//  WifiService.hpp — the arm's Wi-Fi link to the PC, in one of two ways:
//
//    own network   the ESP32 is the access point (cfg::OWN_IP); the PC joins it with the
//                  fixed address cfg::OWN_PC_IP, so nothing changes from place to place
//    join          the ESP32 joins an existing network and reconnects if the link drops
// =============================================================================
#ifndef WIFI_SERVICE_HPP
#define WIFI_SERVICE_HPP

#include <Arduino.h>

class WifiService {
public:
    // Starts the arm's own network. The password needs at least 8 characters.
    bool beginOwnNetwork(const char* ssid, const char* password);
    // Blocks until connected or WIFI_CONNECT_TIMEOUT_MS. Returns true on success.
    bool join(const char* ssid, const char* password);

    static bool linkUp();   // joined a network / at least one device on the own network
    int rssi() const;       // 0 when not connected or on the own network
};

#endif  // WIFI_SERVICE_HPP
