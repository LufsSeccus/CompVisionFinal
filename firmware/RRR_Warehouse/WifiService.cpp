#include "WifiService.hpp"

#include <WiFi.h>
#include "Config.hpp"

bool WifiService::begin(const char* ssid, const char* password) {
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

bool WifiService::isConnected() const { return WiFi.status() == WL_CONNECTED; }

IPAddress WifiService::ip() const { return WiFi.localIP(); }

int WifiService::rssi() const { return isConnected() ? WiFi.RSSI() : 0; }
