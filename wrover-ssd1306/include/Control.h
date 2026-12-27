#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace control {
inline float clamp(float v, float lo, float hi) {
    return std::max(lo, std::min(v, hi));
}

struct Stick {
    float x;
    float y;
};

inline Stick deadzone(float x, float y, float zone) {
    const float radius = std::sqrt(x * x + y * y);
    if (radius <= zone) return {0, 0};
    const float scale = (std::min(radius, 1.0f) - zone) / (1.0f - zone);
    return {x * scale / radius, y * scale / radius};
}

// +forward, +right, +clockwise; positive wheel speed rolls that wheel forward.
inline std::array<float, 4> mix(float forward, float right, float clockwise,
                                float maxRpm) {
    std::array<float, 4> w = {{
        forward + right + clockwise, forward - right - clockwise,
        forward - right + clockwise, forward + right - clockwise
    }};
    float peak = 1.0f;
    for (float v : w) peak = std::max(peak, std::fabs(v));
    for (float& v : w) v = v * maxRpm / peak;
    return w;
}

inline float slew(float current, float target, float maxStep) {
    return current + clamp(target - current, -maxStep, maxStep);
}

class Pid {
 public:
    Pid(float p, float i, float d, float f, float limit)
        : kp_(p), ki_(i), kd_(d), kf_(f), limit_(limit) {}

    void reset(float measured = 0) {
        integral_ = 0;
        previous_ = measured;
        derivative_ = 0;
        initialized_ = false;
    }

    float update(float target, float measured, float dt) {
        if (!(dt > 0) || !std::isfinite(target) || !std::isfinite(measured)) {
            reset();
            return 0;
        }
        const float error = target - measured;
        const float rawDerivative = initialized_ ? (measured - previous_) / dt : 0;
        derivative_ += dt / (0.06f + dt) * (rawDerivative - derivative_);
        previous_ = measured;
        initialized_ = true;
        const float candidate = clamp(integral_ + ki_ * error * dt, -limit_, limit_);
        const float base = kf_ * target + kp_ * error - kd_ * derivative_;
        const float raw = base + candidate;
        if ((raw <= limit_ && raw >= -limit_) ||
            (raw > limit_ && error < 0) || (raw < -limit_ && error > 0)) {
            integral_ = candidate;
        }
        return clamp(base + integral_, -limit_, limit_);
    }

 private:
    float kp_, ki_, kd_, kf_, limit_;
    float integral_ = 0;
    float previous_ = 0;
    float derivative_ = 0;
    bool initialized_ = false;
};

enum class State { Locked, WaitNeutral, Ready, Driving, Fault };

class Safety {
 public:
    State state = State::WaitNeutral;
    const char* fault = "";

    void trip(const char* reason) {
        fault = reason;
        state = State::Fault;
    }

    bool update(bool calibrated, bool fresh, bool neutral, bool deadman,
                bool stop, bool acknowledge) {
        if (!calibrated) {
            state = State::Locked;
            return false;
        }
        if (stop) trip("STOP");
        if (!fresh) {
            if (state == State::Driving) trip("LINK TIMEOUT");
            else if (state != State::Fault) state = State::WaitNeutral;
            return false;
        }
        if (state == State::Fault) {
            if (!stop && acknowledge && neutral && !deadman) {
                fault = "";
                state = State::WaitNeutral;
            }
            return false;
        }
        if (state == State::Locked) state = State::WaitNeutral;
        if (state == State::WaitNeutral) {
            if (neutral && !deadman) state = State::Ready;
            return false;
        }
        if (state == State::Ready && deadman) {
            // A deadman press with a displaced stick cannot start the car.
            if (neutral) state = State::Driving;
            else state = State::WaitNeutral;
        }
        if (state == State::Driving && !deadman) state = State::WaitNeutral;
        return state == State::Driving;
    }
};

// Forces a zero-output coast period before applying opposite polarity.
class ReversalGuard {
 public:
    explicit ReversalGuard(uint32_t coastMs) : coastMs_(coastMs) {}

    float apply(float duty, uint32_t now) {
        const int sign = (duty > 0) - (duty < 0);
        if (sign == 0) {
            if (lastSign_ != 0 && !coasting_) {
                coasting_ = true;
                stoppedAt_ = now;
            }
            return 0;
        }
        if (lastSign_ != 0 && sign != lastSign_) {
            if (!coasting_) {
                coasting_ = true;
                stoppedAt_ = now;
            }
            if (static_cast<uint32_t>(now - stoppedAt_) < coastMs_) return 0;
        }
        coasting_ = false;
        lastSign_ = sign;
        return duty;
    }

 private:
    uint32_t coastMs_;
    uint32_t stoppedAt_ = 0;
    int lastSign_ = 0;
    bool coasting_ = false;
};
}  // namespace control
