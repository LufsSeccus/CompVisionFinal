#include "SerialConsole.hpp"

#include <Arduino.h>

void SerialConsole::poll(uint32_t now_ms) {
    int budget = 128;                      // bound work per loop iteration
    while (Serial.available() && budget--) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            if (!overflow_ && len_ > 0) {
                buf_[len_] = '\0';
                last_rx_ms_ = now_ms;
                if (handler_) handler_(buf_, ctx_);
            }
            len_ = 0;
            overflow_ = false;
            continue;
        }
        if (len_ < kLineMax - 1) buf_[len_++] = c;
        else overflow_ = true;             // drop over-long line entirely
    }
}
