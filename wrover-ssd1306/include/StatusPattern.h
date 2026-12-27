#pragma once

#include "Control.h"
#include "EncoderVerification.h"

namespace status_led {
enum class Status {
    Startup, Fault, Locked, NoInput, WaitNeutral, Ready, Driving,
    BenchIdle, BenchManual, BenchWait, BenchRunning, BenchPass, BenchFail
};

struct Color {
    uint8_t r, g, b;
};
inline bool operator==(Color a, Color b) {
    return a.r == b.r && a.g == b.g && a.b == b.b;
}

inline Status driving(control::State state, bool fresh) {
    if (state == control::State::Fault) return Status::Fault;
    if (state == control::State::Locked) return Status::Locked;
    if (!fresh) return Status::NoInput;
    switch (state) {
        case control::State::WaitNeutral: return Status::WaitNeutral;
        case control::State::Ready: return Status::Ready;
        case control::State::Driving: return Status::Driving;
        default: return Status::Fault;
    }
}

inline Status bench(verification::State state, const char* result) {
    switch (state) {
        case verification::State::Idle: return Status::BenchIdle;
        case verification::State::Manual: return Status::BenchManual;
        case verification::State::WaitRelease:
        case verification::State::WaitPress: return Status::BenchWait;
        case verification::State::Running: return Status::BenchRunning;
        case verification::State::Complete:
            return result && std::strcmp(result, "PASS") == 0
                ? Status::BenchPass : Status::BenchFail;
        case verification::State::Fault: return Status::Fault;
    }
    return Status::Fault;
}

// elapsed is unsigned time since the most recent status change.
inline Color color(Status status, uint32_t elapsed, uint8_t brightness) {
    const Color off = {0, 0, 0};
    const Color red = {brightness, 0, 0};
    const Color green = {0, brightness, 0};
    const Color cyan = {0, brightness, brightness};
    const Color yellow = {brightness, brightness, 0};
    const Color violet = {brightness, 0, brightness};
    switch (status) {
        case Status::Startup: return {brightness, brightness, brightness};
        case Status::Fault: return elapsed % 250 < 125 ? red : off;
        case Status::Locked:
            return {brightness, static_cast<uint8_t>(brightness / 3), 0};
        case Status::NoInput:
            return elapsed % 1000 < 500 ? Color{0, 0, brightness} : off;
        case Status::WaitNeutral:
        case Status::BenchWait: return elapsed % 500 < 250 ? yellow : off;
        case Status::Ready:
        case Status::BenchPass: return green;
        case Status::Driving: return cyan;
        case Status::BenchIdle: return violet;
        case Status::BenchManual: return elapsed % 1000 < 500 ? violet : off;
        case Status::BenchRunning: return elapsed % 250 < 125 ? cyan : off;
        case Status::BenchFail: return red;
    }
    return red;
}
}  // namespace status_led
