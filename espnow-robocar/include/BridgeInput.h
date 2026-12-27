#pragma once

#include "LinkConfig.h"
#include "Protocol.h"
#include "Config.h"
#include "Control.h"

#include <algorithm>

namespace remote {
class BridgeInput {
 public:
    void disconnect() {
        connected_ = received_ = previousStop_ = previousCross_ = false;
    }
    void sample(int x, int y, uint16_t buttons, uint8_t battery, uint32_t now) {
        if ((buttons & wire::Stop) && !previousStop_) ++value_.stopEvent;
        const auto stick = control::deadzone(
            x / 512.0f, y / 512.0f, config::kDeadzone);
        if ((buttons & wire::Cross) && !previousCross_ && stick.x == 0 && stick.y == 0 &&
            !(buttons & (wire::Deadman | wire::Stop | wire::Left | wire::Right)))
            ++value_.resetEvent;
        previousStop_ = buttons & wire::Stop;
        previousCross_ = buttons & wire::Cross;
        value_.x = static_cast<int16_t>(std::max(-512, std::min(x, 512)));
        value_.y = static_cast<int16_t>(std::max(-512, std::min(y, 512)));
        value_.buttons = buttons | wire::Connected;
        value_.battery = battery;
        ++value_.sample;
        at_ = now;
        connected_ = received_ = true;
    }
    bool fresh(uint32_t now) const {
        return connected_ && received_ && now - at_ <= link_config::kControllerTimeoutMs;
    }
    uint8_t battery() const { return value_.battery; }
    wire::Command command(uint32_t car, uint32_t bridge, uint32_t sequence,
                          uint32_t now, bool returnLinkFresh) const {
        wire::Command c = value_;
        c.carSession = car;
        c.bridgeSession = bridge;
        c.sequence = sequence;
        c.ageMs = received_ ? wire::age16(now - at_) : UINT16_MAX;
        if (!fresh(now) || !returnLinkFresh) {
            c.x = c.y = 0;
            c.buttons &= wire::Stop;
        }
        return c;
    }
 private:
    wire::Command value_;
    uint32_t at_ = 0;
    bool connected_ = false, received_ = false;
    bool previousStop_ = false, previousCross_ = false;
};
}  // namespace remote
