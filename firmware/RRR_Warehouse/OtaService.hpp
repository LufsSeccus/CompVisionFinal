// =============================================================================
//  OtaService.hpp — firmware updates over Wi-Fi (tools/arm.sh flash wifi).
//
//  The flash holds two copies of the program. An update is written to the copy that is not
//  running; only when it has arrived completely and its checksum is right does the ESP32
//  restart into it. A broken transfer leaves the old program in place.
// =============================================================================
#ifndef OTA_SERVICE_HPP
#define OTA_SERVICE_HPP

class OtaService {
public:
    using Callback = void (*)(void* ctx);

    // on_start runs before the first byte is written, on_fail when the update did not work out.
    // No password -> updates stay off.
    void begin(const char* password, Callback on_start, Callback on_fail, void* ctx);
    // Call regularly while the arm stands still. Blocks for the whole update once one starts.
    void poll();

private:
    const char* password_ = nullptr;
    bool        listening_ = false;
};

#endif  // OTA_SERVICE_HPP
