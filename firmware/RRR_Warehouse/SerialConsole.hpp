// =============================================================================
//  SerialConsole.hpp — USB serial accepts the same text commands as the ROS
//  /command topic (bench testing without Wi-Fi/agent). Replies print as JSON.
// =============================================================================
#ifndef SERIAL_CONSOLE_HPP
#define SERIAL_CONSOLE_HPP

#include <stddef.h>
#include <stdint.h>

class SerialConsole {
public:
    using LineHandler = void (*)(const char* line, void* ctx);

    void begin(LineHandler handler, void* ctx) { handler_ = handler; ctx_ = ctx; }
    void poll(uint32_t now_ms);
    uint32_t lastRxMs() const { return last_rx_ms_; }

private:
    static constexpr size_t kLineMax = 128;
    char        buf_[kLineMax];
    size_t      len_ = 0;
    bool        overflow_ = false;
    LineHandler handler_ = nullptr;
    void*       ctx_ = nullptr;
    uint32_t    last_rx_ms_ = 0;
};

#endif  // SERIAL_CONSOLE_HPP
