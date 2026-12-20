#include "WifiService.hpp"

#include <WiFi.h>
#include "Config.hpp"

bool WifiService::beginOwnNetwork(const char* ssid, const char* password) {
    if (!password || strlen(password) < 8) {
        Serial.println("[NET] own network needs a password of 8+ characters (Secrets.hpp)");
        return false;
    }
    IPAddress ip, mask(255, 255, 255, 0);
    ip.fromString(cfg::OWN_IP);
    WiFi.mode(WIFI_AP);
    WiFi.softAPsetHostname(cfg::DEVICE_NAME);
    const bool ok = WiFi.softAPConfig(ip, ip, mask) &&
                    WiFi.softAP(ssid, password, cfg::OWN_CHANNEL, 0, cfg::OWN_MAX_CLIENTS);
    WiFi.setSleep(false);
    if (ok) Serial.printf("[NET] own network \"%s\", ip=%s, PC expected at %s\n", ssid,
                          WiFi.softAPIP().toString().c_str(), cfg::OWN_PC_IP);
    else    Serial.println("[NET] could not start the own network");
    return ok;
}

bool WifiService::join(const char* ssid, const char* password) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(cfg::DEVICE_NAME);
    WiFi.setSleep(false);              // lower latency for control traffic
    WiFi.setAutoReconnect(true);

    if (!ssid || !*ssid) {
        Serial.println("[NET] no SSID configured (Secrets.hpp)");
        return false;
    }
    WiFi.begin(ssid, password);

    Serial.printf("[NET] joining \"%s\"", ssid);
    const uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < cfg::WIFI_CONNECT_TIMEOUT_MS) {
        delay(250);
        Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[NET] not connected yet (auto-reconnect keeps trying)");
        return false;
    }
    Serial.printf("[NET] ip=%s rssi=%d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    return true;
}

bool WifiService::linkUp() {
    return WiFi.getMode() == WIFI_AP ? WiFi.softAPgetStationNum() > 0
                                     : WiFi.status() == WL_CONNECTED;
}

int WifiService::rssi() const { return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }
