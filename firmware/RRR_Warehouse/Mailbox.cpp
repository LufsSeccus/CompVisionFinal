#include "Mailbox.hpp"

#include <string.h>

namespace {
constexpr UBaseType_t kCmdDepth = 16;
constexpr UBaseType_t kAckDepth = 8;
constexpr size_t      kAckLen   = Mailbox::kLineLen * 2;
}  // namespace

void Mailbox::begin() {
    cmd_q_ = xQueueCreate(kCmdDepth, kLineLen);
    ack_q_ = xQueueCreate(kAckDepth, kAckLen);
}

bool Mailbox::pushCommand(const char* line) {
    char buf[kLineLen];
    strncpy(buf, line, kLineLen - 1);
    buf[kLineLen - 1] = '\0';
    return xQueueSend(cmd_q_, buf, 0) == pdTRUE;
}

bool Mailbox::popCommand(char (&out)[kLineLen]) {
    return xQueueReceive(cmd_q_, out, 0) == pdTRUE;
}

bool Mailbox::pushAck(const char* json) {
    char buf[kAckLen];
    strncpy(buf, json, kAckLen - 1);
    buf[kAckLen - 1] = '\0';
    if (xQueueSend(ack_q_, buf, 0) == pdTRUE) return true;
    // Queue full (agent offline): drop the oldest ack, keep the newest.
    char drop[kAckLen];
    xQueueReceive(ack_q_, drop, 0);
    return xQueueSend(ack_q_, buf, 0) == pdTRUE;
}

bool Mailbox::popAck(char (&out)[kLineLen * 2]) {
    return xQueueReceive(ack_q_, out, 0) == pdTRUE;
}

void Mailbox::writeSnapshot(const ArmSnapshot& s) {
    portENTER_CRITICAL(&mux_);
    snap_ = s;
    portEXIT_CRITICAL(&mux_);
}

ArmSnapshot Mailbox::readSnapshot() {
    portENTER_CRITICAL(&mux_);
    ArmSnapshot s = snap_;
    portEXIT_CRITICAL(&mux_);
    return s;
}
