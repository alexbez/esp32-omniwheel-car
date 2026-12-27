#pragma once

#include "Config.h"
#include "VerificationConfig.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace verification {
namespace limits = verification_config;

inline int32_t difference(uint32_t a, uint32_t b) {
    const uint32_t delta = a - b;
    return static_cast<int32_t>(delta <= INT32_MAX
        ? static_cast<int64_t>(delta) : static_cast<int64_t>(delta) - 0x100000000LL);
}

inline uint32_t magnitude(int32_t value) {
    return static_cast<uint32_t>(value < 0 ? -static_cast<int64_t>(value) : value);
}

struct Snapshot {
    uint32_t counts[4] = {};
    uint32_t edges[4] = {};
};

enum class Kind { Invalid, Hello, Heartbeat, Confirm, Reset, Stop, Status, Manual, End, Run };
struct Command {
    Kind kind = Kind::Invalid;
    unsigned wheel = 0;
    unsigned turns = 0;
    int direction = 0;
    unsigned percent = 0;
};

inline bool integer(const char* text, long minimum, long maximum, long& value) {
    if (!text || !*text || std::strlen(text) > 8) return false;
    char* end = nullptr;
    value = std::strtol(text, &end, 10);
    return end && *end == '\0' && value >= minimum && value <= maximum;
}

// Fixed memory, bounded token count, exact arity; no partial-command execution.
inline Command parse(const char* line) {
    Command result;
    if (!line || std::strlen(line) >= 96) return result;
    char copy[96];
    std::strcpy(copy, line);
    char* tokens[7] = {};
    unsigned n = 0;
    char* save = nullptr;
    for (char* t = strtok_r(copy, " \t\r", &save); t;
         t = strtok_r(nullptr, " \t\r", &save)) {
        if (n == 7) return result;
        tokens[n++] = t;
    }
    if (n == 1) {
        const char* names[] = {"HELLO", "HB", "RESET", "STOP", "STATUS", "END"};
        const Kind kinds[] = {Kind::Hello, Kind::Heartbeat, Kind::Reset,
                              Kind::Stop, Kind::Status, Kind::End};
        for (unsigned i = 0; i < 6; ++i)
            if (!std::strcmp(tokens[0], names[i])) result.kind = kinds[i];
        return result;
    }
    if (n == 2 && !std::strcmp(tokens[0], "CONFIRM") &&
        !std::strcmp(tokens[1], "BENCH")) {
        result.kind = Kind::Confirm;
        return result;
    }
    if (n != 3 && n != 5) return result;
    bool wheelFound = false;
    for (unsigned i = 0; i < 4; ++i) {
        if (!std::strcmp(tokens[1], config::kWheels[i].name)) {
            result.wheel = i;
            wheelFound = true;
        }
    }
    if (!wheelFound) return result;
    long turns = 0;
    if (n == 3 && !std::strcmp(tokens[0], "MANUAL") &&
        integer(tokens[2], 1, limits::kMaxTurns, turns)) {
        result.kind = Kind::Manual;
        result.turns = static_cast<unsigned>(turns);
    }
    long direction = 0;
    long percent = 0;
    if (n == 5 && !std::strcmp(tokens[0], "RUN") &&
        integer(tokens[2], -1, 1, direction) && direction != 0 &&
        integer(tokens[3], 1, 25, percent) &&
        integer(tokens[4], 1, limits::kMaxTurns, turns)) {
        result.kind = Kind::Run;
        result.direction = static_cast<int>(direction);
        result.percent = static_cast<unsigned>(percent);
        result.turns = static_cast<unsigned>(turns);
    }
    return result;
}

enum class State { Idle, Manual, WaitRelease, WaitPress, Running, Complete, Fault };
inline const char* stateName(State state) {
    switch (state) {
        case State::Idle: return "idle";
        case State::Manual: return "manual";
        case State::WaitRelease: return "wait_release";
        case State::WaitPress: return "wait_press";
        case State::Running: return "running";
        case State::Complete: return "complete";
        case State::Fault: return "fault";
    }
    return "fault";
}

struct Result {
    bool indexed = false;
    unsigned wheel = 0;
    unsigned turns = 0;
    int commandDirection = 0;
    int32_t delta = 0;
    float cpr = 0;
    float errorPercent = 0;
    float inferredRatio = 0;
    uint32_t durationMs = 0;
    float referenceRpm = 0;
    const char* status = "NOT_MEASURED";
};

class Session {
 public:
    explicit Session(bool powered = limits::kPoweredTestsEnabled,
                     bool index = limits::kOutputIndexEnabled)
        : powered_(powered), index_(index) {}

    State state = State::Idle;
    const char* fault = "";
    bool resultReady = false;
    bool abortReady = false;
    Result result;
    unsigned wheel = 0;
    unsigned indexEdges = 0;

    bool active() const {
        return state == State::Manual || state == State::WaitRelease ||
               state == State::WaitPress || state == State::Running;
    }

    void abort(const char* reason, uint32_t now) {
        state = State::Fault;
        fault = reason;
        confirmed_ = false;
        resultReady = false;
        abortReady = true;
        stoppedAt_ = now;
    }

    // Adapter calls tick before accepting commands or applying motor outputs.
    void tick(uint32_t now, const Snapshot& sample, bool held, bool stop = false) {
        if (!initialized_) {
            previous_ = sample;
            previousMs_ = now;
            quietAt_ = stoppedAt_ = now;
            initialized_ = true;
        }
        const uint32_t dt = now - previousMs_;
        bool moved = false;
        bool selectedMoved = false;
        bool otherMoved = false;
        bool excessive = false;
        bool reversed = false;
        bool mixedDirection = false;
        for (unsigned i = 0; i < 4; ++i) {
            const uint32_t edges = sample.edges[i] - previous_.edges[i];
            moved = moved || edges != 0;
            if (i == wheel) {
                selectedMoved = edges != 0;
                const int32_t delta = difference(sample.counts[i], previous_.counts[i]);
                reversed = static_cast<int64_t>(delta) * direction_ < 0;
                mixedDirection = magnitude(delta) != edges;
            } else {
                otherMoved = otherMoved || edges != 0;
            }
            excessive = excessive || edges >
                (static_cast<uint64_t>(limits::kMaxEdgesPerSecond) * dt / 1000 + 4);
        }
        if (moved) quietAt_ = now;
        previous_ = sample;
        previousMs_ = now;
        if (stop) {
            if (state != State::Fault) abort("STOP_BUTTON", now);
            return;
        }
        if (heartbeatSeen_ && now - heartbeatAt_ > limits::kHeartbeatMs)
            confirmed_ = false;
        if (!active()) return;
        if (dt > limits::kLoopGapMs) return abort("LOOP_OVERRUN", now);
        if (!heartbeatSeen_ || now - heartbeatAt_ > limits::kHeartbeatMs)
            return abort("HEARTBEAT_TIMEOUT", now);
        if (state == State::Manual) {
            if (otherMoved) return abort("OTHER_WHEEL_ACTIVITY", now);
            if (now - requestedAt_ >= limits::kManualMs) abort("MANUAL_TIMEOUT", now);
            return;
        }
        if (otherMoved) return abort("OTHER_WHEEL_ACTIVITY", now);
        if (excessive) return abort("EXCESSIVE_ENCODER_RATE", now);
        if (state == State::WaitRelease || state == State::WaitPress) {
            if (now - requestedAt_ >= limits::kAuthorizationMs)
                return abort("AUTHORIZATION_TIMEOUT", now);
            if (moved) return abort("MOTION_BEFORE_AUTHORIZATION", now);
            if (state == State::WaitRelease) {
                if (held) releaseAt_ = now;
                else if (now - releaseAt_ >= limits::kReleaseMs) state = State::WaitPress;
            } else if (held) {
                state = State::Running;
                runningAt_ = progressAt_ = indexAt_ = now;
            }
            return;
        }
        if (!held) return abort("DEADMAN_RELEASED", now);
        if (reversed) return abort("REVERSED_ENCODER", now);
        if (mixedDirection) return abort("INCONSISTENT_ENCODER_DIRECTION", now);
        if (selectedMoved) {
            progressSeen_ = true;
            progressAt_ = now;
        }
        if (now - runningAt_ >= limits::kTrialMs) return abort("TRIAL_TIMEOUT", now);
        if (now - progressAt_ >= (progressSeen_
                ? limits::kProgressMs : limits::kStartupProgressMs))
            return abort("NO_ENCODER_PROGRESS", now);
        if (now - indexAt_ >= limits::kIndexTimeoutMs) abort("INDEX_TIMEOUT", now);
    }

    bool command(const Command& cmd, uint32_t now, const Snapshot& sample, bool held) {
        switch (cmd.kind) {
            case Kind::Heartbeat:
                heartbeatSeen_ = true;
                heartbeatAt_ = now;
                return true;
            case Kind::Hello:
            case Kind::Status:
                return true;
            case Kind::Stop:
                abort("HOST_STOP", now);
                return true;
            case Kind::Reset:
                if (active() || held || !stationary(now))
                    return reject("RESET_NOT_SAFE", now);
                state = State::Idle;
                fault = "";
                abortReady = resultReady = false;
                confirmed_ = false;
                return true;
            case Kind::Confirm:
                if (active() || state == State::Fault || held || !stationary(now))
                    return reject("CONFIRM_NOT_SAFE", now);
                confirmed_ = true;
                return true;
            case Kind::End:
                if (state != State::Manual || !stationary(now))
                    return reject("END_NOT_STATIONARY", now);
                finish(sample.counts[wheel], now, false,
                       sample.edges[wheel] - baselineEdges_);
                return true;
            case Kind::Manual:
            case Kind::Run:
                break;
            default:
                return reject("INVALID_COMMAND", now);
        }
        if (!initialized_ || active() || state == State::Fault || !stationary(now) ||
            !heartbeatSeen_ || now - heartbeatAt_ > limits::kHeartbeatMs)
            return reject("NOT_READY", now);
        if (cmd.wheel >= 4 || cmd.turns == 0 || cmd.turns > limits::kMaxTurns)
            return reject("INVALID_ARGUMENT", now);
        if (cmd.kind == Kind::Run &&
            (!powered_ || !index_ || !confirmed_ || cmd.percent == 0 ||
             cmd.percent > 25 || (cmd.direction != 1 && cmd.direction != -1)))
            return reject("POWERED_NOT_AUTHORIZED", now);
        wheel = cmd.wheel;
        turns_ = cmd.turns;
        direction_ = cmd.direction;
        percent_ = cmd.percent;
        baseline_ = sample.counts[wheel];
        baselineEdges_ = sample.edges[wheel];
        requestedAt_ = releaseAt_ = now;
        progressSeen_ = false;
        indexEdges = 0;
        fault = "";
        resultReady = false;
        state = cmd.kind == Kind::Manual ? State::Manual : State::WaitRelease;
        return true;
    }

    // Count was atomically captured at the sensor edge, not at the next loop tick.
    void index(uint32_t edgeMs, uint32_t count, uint32_t now) {
        if (state != State::Running) return;
        if (indexEdges != 0) {
            const uint32_t interval = edgeMs - indexAt_;
            if (interval < limits::kMinIndexMs || interval >= limits::kIndexTimeoutMs)
                return abort("IMPLAUSIBLE_INDEX_INTERVAL", now);
            if (static_cast<int64_t>(difference(count, lastIndexCount_)) * direction_ <= 0)
                return abort("INDEX_WITHOUT_FORWARD_COUNTS", now);
        }
        if (indexEdges == 0) {
            baseline_ = count;
            firstIndexAt_ = edgeMs;
        }
        indexAt_ = edgeMs;
        lastIndexCount_ = count;
        ++indexEdges;
        if (indexEdges == turns_ + 1) finish(count, now, true, 0);
    }

    float duty(uint32_t now) const {
        if (state != State::Running) return 0;
        const float ramp = static_cast<float>(now - runningAt_) * 0.001f *
                           limits::kDutyPerSecond;
        return direction_ * std::min(limits::kMaxDuty,
                                     std::min(percent_ * 0.01f, ramp));
    }

    bool stationary(uint32_t now) const {
        return initialized_ && now - quietAt_ >= limits::kStationaryMs &&
               now - stoppedAt_ >= limits::kDwellMs;
    }

 private:
    bool powered_;
    bool index_;
    bool initialized_ = false;
    bool heartbeatSeen_ = false;
    bool confirmed_ = false;
    bool progressSeen_ = false;
    Snapshot previous_;
    uint32_t previousMs_ = 0;
    uint32_t quietAt_ = 0;
    uint32_t stoppedAt_ = 0;
    uint32_t heartbeatAt_ = 0;
    uint32_t requestedAt_ = 0;
    uint32_t releaseAt_ = 0;
    uint32_t runningAt_ = 0;
    uint32_t progressAt_ = 0;
    uint32_t indexAt_ = 0;
    uint32_t firstIndexAt_ = 0;
    uint32_t lastIndexCount_ = 0;
    uint32_t baseline_ = 0;
    uint32_t baselineEdges_ = 0;
    unsigned turns_ = 0;
    unsigned percent_ = 0;
    int direction_ = 0;

    bool reject(const char* reason, uint32_t now) {
        abort(reason, now);
        return false;
    }

    void finish(uint32_t count, uint32_t now, bool indexed, uint32_t rawEdges) {
        result = Result{};
        result.indexed = indexed;
        result.wheel = wheel;
        result.turns = turns_;
        result.commandDirection = indexed ? direction_ : 0;
        result.delta = difference(count, baseline_);
        result.durationMs = indexed ? indexAt_ - firstIndexAt_ : now - requestedAt_;
        if (indexed && result.durationMs)
            result.referenceRpm = turns_ * 60000.0f / result.durationMs;
        if (result.delta != 0) {
            result.cpr = static_cast<float>(magnitude(result.delta)) / turns_;
            result.errorPercent = 100.0f * (result.cpr / config::kCountsPerWheelRev - 1);
            result.inferredRatio = result.cpr / limits::kEncoderPulsesPerMotorRev;
            const bool consistent = indexed ||
                rawEdges == magnitude(result.delta);
            result.status = consistent &&
                std::fabs(result.errorPercent) <= limits::kTolerancePercent ? "PASS" : "FAIL";
        }
        state = State::Complete;
        stoppedAt_ = now;
        resultReady = true;
    }
};
}  // namespace verification
