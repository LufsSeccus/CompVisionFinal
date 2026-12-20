#include "OtaService.hpp"

#include <ArduinoOTA.h>
#include "Config.hpp"
#include "WifiService.hpp"

void OtaService::begin(const char* password, Callback on_start, Callback on_fail, void* ctx) {
    if (!password || strlen(password) < 8) {
        Serial.println("[OTA] off: set OTA_PASSWORD (8+ characters) in Secrets.hpp");
        return;
    }
    password_ = password;
    ArduinoOTA.setHostname(cfg::DEVICE_NAME);
    ArduinoOTA.setPassword(password);
    ArduinoOTA.onStart([on_start, ctx]() {
        Serial.println("[OTA] update started");
        on_start(ctx);
    });
    ArduinoOTA.onEnd([]() { Serial.println("[OTA] done, restarting"); });
    ArduinoOTA.onError([on_fail, ctx](ota_error_t e) {
        Serial.printf("[OTA] failed (%u): the old program keeps running\n", (unsigned)e);
        on_fail(ctx);
    });
}

void OtaService::poll() {
    if (!password_) return;
    if (!listening_) {
        if (!WifiService::linkUp()) return;
        ArduinoOTA.begin();
        listening_ = true;
        Serial.println("[OTA] ready for updates over Wi-Fi");
    }
    ArduinoOTA.handle();
}
