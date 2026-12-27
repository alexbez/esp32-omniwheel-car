#pragma once

#include "Config.h"
#include "Control.h"
#include "LinkConfig.h"
#include "Protocol.h"

namespace remote {
class Receiver {
 public:
    explicit Receiver(uint32_t session) : session_(session) {}
    control::Safety safety;
    bool rotateRequested = false;

    uint32_t session() const { return session_; }
    uint32_t bridgeSession() const { return bound_ ? input_.bridgeSession : 0; }
    uint32_t sequence() const { return bound_ ? input_.sequence : 0; }
    uint8_t battery() const { return input_.battery; }
    uint32_t radioAge(uint32_t now) const { return bound_ ? now - packetAt_ : UINT32_MAX; }
    uint32_t sourceAge(uint32_t now) const { return sourceSeen_ ? now - sampleAt_ : UINT32_MAX; }
    bool fresh(uint32_t now) const {
        return bound_ && !rotateRequested && (input_.buttons & wire::Connected) &&
               radioAge(now) <= link_config::kRadioTimeoutMs &&
               sourceAge(now) <= link_config::kControllerTimeoutMs;
    }
    void trip(wire::Fault fault) {
        pendingReset_ = false;
        safety.trip(wire::faultName(fault));
    }

    void rotate(uint32_t session) {
        session_ = session;
        bound_ = sourceSeen_ = pendingReset_ = false;
        rotateRequested = false;
        input_ = wire::Command{};
        forward_ = right_ = turn_ = 0;
        if (safety.state != control::State::Fault)
            safety.state = control::State::WaitNeutral;
    }

    bool receive(const wire::Command& c, uint32_t arrival, uint32_t now) {
        if (!wire::valid(c) || c.carSession != session_ || rotateRequested ||
            now - arrival > link_config::kRadioTimeoutMs) return false;
        if (bound_) {
            if (arrival - packetAt_ > link_config::kRadioTimeoutMs ||
                (sourceSeen_ && arrival - sampleAt_ > link_config::kControllerTimeoutMs)) {
                if (safety.state == control::State::Driving)
                    trip(arrival - packetAt_ > link_config::kRadioTimeoutMs
                        ? wire::Fault::RadioTimeout : wire::Fault::ControllerTimeout);
                rotateRequested = true;
                return false;
            }
            if (c.bridgeSession != input_.bridgeSession) {
                trip(wire::Fault::Session);
                rotateRequested = true;
                return false;
            }
            // A late frame must never refresh either timeout or undo a stop.
            if (!wire::newer(c.sequence, input_.sequence) ||
                (c.sample != input_.sample && !wire::newer(c.sample, input_.sample)) ||
                (c.stopEvent != input_.stopEvent && !wire::newer(c.stopEvent, input_.stopEvent)) ||
                (c.resetEvent != input_.resetEvent && !wire::newer(c.resetEvent, input_.resetEvent)))
                return false;
            // A heartbeat cannot invent a changed DS4 sample.
            if (c.sample == input_.sample && (c.buttons & wire::Connected) &&
                (c.x != input_.x || c.y != input_.y || c.buttons != input_.buttons ||
                 c.stopEvent != input_.stopEvent || c.resetEvent != input_.resetEvent))
                return false;
        }
        const bool first = !bound_;
        const bool newSample = first || c.sample != input_.sample;
        const bool stopEdge = !first && c.stopEvent != input_.stopEvent;
        const bool resetEdge = !first && c.resetEvent != input_.resetEvent;
        if (newSample && (c.buttons & wire::Connected)) {
            sampleAt_ = arrival - c.ageMs;
            sourceSeen_ = true;
        }
        input_ = c;
        bound_ = true;
        packetAt_ = arrival;
        const auto stick = control::deadzone(c.x / 512.0f, c.y / 512.0f, config::kDeadzone);
        right_ = stick.x;
        forward_ = stick.y;
        turn_ = ((c.buttons & wire::Right ? 1 : 0) -
                 (c.buttons & wire::Left ? 1 : 0)) * 0.5f;
        // A later queued packet cannot erase an already-observed release or
        // invalid enable press before the application gets to tick().
        if (safety.state == control::State::Driving) {
            if (!(c.buttons & wire::Connected) || c.ageMs > link_config::kControllerTimeoutMs)
                trip(wire::Fault::ControllerTimeout);
            else if (!(c.buttons & wire::Deadman))
                safety.state = control::State::WaitNeutral;
        } else if (safety.state == control::State::Ready &&
                   (c.buttons & wire::Deadman) && !neutral()) {
            safety.state = control::State::WaitNeutral;
        }
        if (stopEdge || (c.buttons & wire::Stop)) trip(wire::Fault::Stop);
        // Event counters survive packet loss; acknowledge only from a safe sample.
        if (resetEdge && !stopEdge && fresh(now) && neutral() &&
            !(c.buttons & (wire::Deadman | wire::Stop)))
            pendingReset_ = true;
        return true;
    }

    bool tick(bool calibrated, uint32_t now) {
        const bool current = fresh(now);
        if (bound_ && (radioAge(now) > link_config::kRadioTimeoutMs ||
                       (sourceSeen_ && !current))) {
            if (safety.state == control::State::Driving)
                trip(radioAge(now) > link_config::kRadioTimeoutMs
                    ? wire::Fault::RadioTimeout : wire::Fault::ControllerTimeout);
            rotateRequested = true;
        }
        const bool drive = safety.update(calibrated, current, neutral(),
            input_.buttons & wire::Deadman, input_.buttons & wire::Stop, pendingReset_);
        pendingReset_ = false;
        return drive && !rotateRequested;
    }

    bool neutral() const { return forward_ == 0 && right_ == 0 && turn_ == 0; }
    float forward() const { return forward_; }
    float right() const { return right_; }
    float turn() const { return turn_; }

 private:
    uint32_t session_, packetAt_ = 0, sampleAt_ = 0;
    bool bound_ = false, sourceSeen_ = false, pendingReset_ = false;
    wire::Command input_;
    float forward_ = 0, right_ = 0, turn_ = 0;
};

// Return telemetry is application feedback, not merely a MAC-layer send ACK.
class Feedback {
 public:
    wire::Telemetry value;
    bool accept(const wire::Telemetry& t, uint32_t arrival, uint32_t now,
                uint32_t bridgeSession) {
        if (now - arrival > link_config::kTelemetryTimeoutMs ||
            (t.bridgeSession != 0 && t.bridgeSession != bridgeSession)) return false;
        if (seen_ && t.carSession == value.carSession &&
            !wire::newer(t.sequence, value.sequence)) return false;
        value = t;
        at_ = arrival;
        seen_ = true;
        return true;
    }
    bool fresh(uint32_t now) const {
        return seen_ && now - at_ <= link_config::kTelemetryTimeoutMs;
    }
    void invalidate() { seen_ = false; }
 private:
    bool seen_ = false;
    uint32_t at_ = 0;
};

class BenchFeedback {
 public:
    wire::BenchTelemetry value;
    bool accept(const wire::BenchTelemetry& t, uint32_t arrival, uint32_t now) {
        if (now - arrival > link_config::kTelemetryTimeoutMs ||
            (seen_ && t.session == value.session && !wire::newer(t.sequence, value.sequence)))
            return false;
        value = t;
        at_ = arrival;
        seen_ = true;
        return true;
    }
    bool fresh(uint32_t now) const {
        return seen_ && now - at_ <= link_config::kTelemetryTimeoutMs;
    }
    void invalidate() { seen_ = false; }
 private:
    bool seen_ = false;
    uint32_t at_ = 0;
};
}  // namespace remote
