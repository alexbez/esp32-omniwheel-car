#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>

namespace wire {
constexpr size_t kCommandSize = 44;
constexpr size_t kTelemetrySize = 76;
constexpr size_t kBenchTelemetrySize = 136;
constexpr size_t kMaxSize = kBenchTelemetrySize;
constexpr uint8_t kVersion = 2;  // Rebuild both boards when the wire format changes.
enum Button : uint16_t {
    Connected = 1, Deadman = 2, Stop = 4, Cross = 8, Left = 16, Right = 32
};
enum class Fault : uint8_t {
    None, Stop, RadioTimeout, ControllerTimeout, Session, Overrun,
    Queue, Radio, Watchdog, FL, FR, RL, RR, Unknown
};
inline const char* faultName(Fault f) {
    switch (f) {
        case Fault::None: return "";
        case Fault::Stop: return "STOP";
        case Fault::RadioTimeout: return "RADIO TIMEOUT";
        case Fault::ControllerTimeout: return "DS4 TIMEOUT";
        case Fault::Session: return "SESSION CHANGED";
        case Fault::Overrun: return "LOOP OVERRUN";
        case Fault::Queue: return "RX QUEUE OVERFLOW";
        case Fault::Radio: return "RADIO SETUP FAILED";
        case Fault::Watchdog: return "WATCHDOG FAILED";
        case Fault::FL: return "FL";
        case Fault::FR: return "FR";
        case Fault::RL: return "RL";
        case Fault::RR: return "RR";
        default: return "UNKNOWN";
    }
}
inline Fault faultCode(const char* name) {
    for (unsigned i = 0; i < static_cast<unsigned>(Fault::Unknown); ++i) {
        const auto f = static_cast<Fault>(i);
        if (!std::strcmp(name, faultName(f))) return f;
    }
    return Fault::Unknown;
}
inline bool newer(uint32_t value, uint32_t previous) {
    const uint32_t delta = value - previous;
    return delta != 0 && delta < 0x80000000U;
}
inline uint16_t age16(uint32_t age) {
    return static_cast<uint16_t>(age < UINT16_MAX ? age : UINT16_MAX);
}
inline void put16(uint8_t* p, uint16_t value) {
    p[0] = value & 255;
    p[1] = value >> 8;
}
inline void put32(uint8_t* p, uint32_t value) {
    put16(p, value & 65535);
    put16(p + 2, value >> 16);
}
inline uint16_t get16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}
inline uint32_t get32(const uint8_t* p) {
    return get16(p) | (static_cast<uint32_t>(get16(p + 2)) << 16);
}
inline int32_t signedCount(uint32_t raw) {
    return static_cast<int32_t>(raw <= INT32_MAX
        ? static_cast<int64_t>(raw) : static_cast<int64_t>(raw) - 0x100000000LL);
}
inline int32_t scaled32(float value, float scale = 1000) {
    if (!std::isfinite(value)) return 0;
    const double v = static_cast<double>(value) * scale;
    if (v >= INT32_MAX) return INT32_MAX;
    if (v <= INT32_MIN) return INT32_MIN;
    return static_cast<int32_t>(std::round(v));
}
inline int16_t signed16(const uint8_t* p) {
    const uint16_t raw = get16(p);
    return static_cast<int16_t>(raw <= INT16_MAX ? raw : static_cast<int32_t>(raw) - 65536);
}
inline void header(uint8_t* p, uint8_t type, uint16_t size) {
    p[0] = 'O'; p[1] = 'M'; p[2] = 'N'; p[3] = 'I';
    p[4] = kVersion;
    p[5] = type;
    put16(p + 6, size);
}
inline bool validHeader(const uint8_t* p, size_t size, uint8_t type, size_t expected) {
    return p && size == expected && p[0] == 'O' && p[1] == 'M' &&
           p[2] == 'N' && p[3] == 'I' && p[4] == kVersion &&
           p[5] == type && get16(p + 6) == expected;
}

struct Command {
    uint32_t carSession = 0, bridgeSession = 0, sequence = 0, sample = 0;
    uint16_t ageMs = UINT16_MAX;
    int16_t x = 0, y = 0;
    uint16_t buttons = 0;
    uint32_t stopEvent = 0, resetEvent = 0;
    uint8_t battery = 0;
};
inline bool valid(const Command& c) {
    return c.carSession && c.bridgeSession &&
           c.x >= -512 && c.x <= 512 && c.y >= -512 && c.y <= 512 &&
           (c.buttons & ~uint16_t(63)) == 0 &&
           ((c.buttons & Connected) || (c.x == 0 && c.y == 0 &&
            (c.buttons & (Deadman | Cross | Left | Right)) == 0));
}
inline void encode(const Command& c, uint8_t* p) {
    std::memset(p, 0, kCommandSize);
    header(p, 1, kCommandSize);
    put32(p + 8, c.carSession); put32(p + 12, c.bridgeSession);
    put32(p + 16, c.sequence); put32(p + 20, c.sample);
    put16(p + 24, c.ageMs); put16(p + 26, static_cast<uint16_t>(c.x));
    put16(p + 28, static_cast<uint16_t>(c.y)); put16(p + 30, c.buttons);
    put32(p + 32, c.stopEvent); put32(p + 36, c.resetEvent);
    p[40] = c.battery;
}
inline bool decode(const uint8_t* p, size_t size, Command& output) {
    if (!validHeader(p, size, 1, kCommandSize) || p[41] || p[42] || p[43])
        return false;
    Command c;
    c.carSession = get32(p + 8); c.bridgeSession = get32(p + 12);
    c.sequence = get32(p + 16); c.sample = get32(p + 20);
    c.ageMs = get16(p + 24); c.x = signed16(p + 26); c.y = signed16(p + 28);
    c.buttons = get16(p + 30); c.stopEvent = get32(p + 32);
    c.resetEvent = get32(p + 36); c.battery = p[40];
    if (!valid(c)) return false;
    output = c;
    return true;
}

struct Telemetry {
    uint32_t carSession = 0, bridgeSession = 0, sequence = 0, commandSequence = 0;
    uint8_t state = 0;
    Fault fault = Fault::None;
    uint8_t flags = 0, battery = 0;  // bit 0 calibrated, bit 1 fresh DS4 input.
    int16_t target[4] = {}, rpm[4] = {}, duty[4] = {};
    uint16_t radioAgeMs = UINT16_MAX, sourceAgeMs = UINT16_MAX;
    int32_t counts[4] = {};
    uint32_t uptimeMs = 0;
};
inline void encode(const Telemetry& t, uint8_t* p) {
    std::memset(p, 0, kTelemetrySize);
    header(p, 2, kTelemetrySize);
    put32(p + 8, t.carSession); put32(p + 12, t.bridgeSession);
    put32(p + 16, t.sequence); put32(p + 20, t.commandSequence);
    p[24] = t.state; p[25] = static_cast<uint8_t>(t.fault);
    p[26] = t.flags; p[27] = t.battery;
    for (unsigned i = 0; i < 4; ++i) {
        put16(p + 28 + 2 * i, static_cast<uint16_t>(t.target[i]));
        put16(p + 36 + 2 * i, static_cast<uint16_t>(t.rpm[i]));
        put16(p + 44 + 2 * i, static_cast<uint16_t>(t.duty[i]));
    }
    put16(p + 52, t.radioAgeMs); put16(p + 54, t.sourceAgeMs);
    for (unsigned i = 0; i < 4; ++i)
        put32(p + 56 + 4 * i, static_cast<uint32_t>(t.counts[i]));
    put32(p + 72, t.uptimeMs);
}
inline bool decode(const uint8_t* p, size_t size, Telemetry& output) {
    if (!validHeader(p, size, 2, kTelemetrySize) || !get32(p + 8) ||
        p[24] > 4 || p[25] > static_cast<uint8_t>(Fault::Unknown) ||
        (p[26] & ~uint8_t(3))) return false;
    Telemetry t;
    t.carSession = get32(p + 8); t.bridgeSession = get32(p + 12);
    t.sequence = get32(p + 16); t.commandSequence = get32(p + 20);
    t.state = p[24]; t.fault = static_cast<Fault>(p[25]);
    t.flags = p[26]; t.battery = p[27];
    for (unsigned i = 0; i < 4; ++i) {
        t.target[i] = signed16(p + 28 + 2 * i);
        t.rpm[i] = signed16(p + 36 + 2 * i);
        t.duty[i] = signed16(p + 44 + 2 * i);
        if (t.target[i] < -600 || t.target[i] > 600 ||
            t.duty[i] < -1000 || t.duty[i] > 1000) return false;
    }
    t.radioAgeMs = get16(p + 52); t.sourceAgeMs = get16(p + 54);
    for (unsigned i = 0; i < 4; ++i)
        t.counts[i] = signedCount(get32(p + 56 + 4 * i));
    t.uptimeMs = get32(p + 72);
    output = t;
    return true;
}

inline const char* benchStateName(uint8_t state) {
    const char* names[] = {"idle", "manual", "wait_release", "wait_press",
                           "running", "complete", "fault"};
    return state < 7 ? names[state] : "?";
}

// Read-only mirror of the USB bench. No radio command can authorize bench motion.
struct BenchTelemetry {
    uint32_t session = 0, sequence = 0, uptimeMs = 0;
    uint8_t state = 0, wheel = 0, flags = 0, resultStatus = 0;
    int32_t counts[4] = {};
    uint32_t edges[4] = {};
    int16_t duty = 0;  // Thousandths.
    uint16_t indexEdges = 0;
    char fault[40] = {};
    int32_t delta = 0;
    uint16_t turns = 0;
    int8_t direction = 0;
    uint8_t resultWheel = 0;
    int32_t cprMilli = 0, errorMilli = 0, ratioMilli = 0;
    uint32_t durationMs = 0;
    int32_t referenceRpmMilli = 0, expectedCprMilli = 0, encoderPulsesMilli = 0;
};
inline void encode(const BenchTelemetry& t, uint8_t* p) {
    std::memset(p, 0, kBenchTelemetrySize);
    header(p, 3, kBenchTelemetrySize);
    put32(p + 8, t.session); put32(p + 12, t.sequence); put32(p + 16, t.uptimeMs);
    p[20] = t.state; p[21] = t.wheel; p[22] = t.flags; p[23] = t.resultStatus;
    for (unsigned i = 0; i < 4; ++i) {
        put32(p + 24 + 4 * i, static_cast<uint32_t>(t.counts[i]));
        put32(p + 40 + 4 * i, t.edges[i]);
    }
    put16(p + 56, static_cast<uint16_t>(t.duty)); put16(p + 58, t.indexEdges);
    std::strncpy(reinterpret_cast<char*>(p + 60), t.fault, 39);
    put32(p + 100, static_cast<uint32_t>(t.delta)); put16(p + 104, t.turns);
    p[106] = static_cast<uint8_t>(t.direction); p[107] = t.resultWheel;
    put32(p + 108, static_cast<uint32_t>(t.cprMilli));
    put32(p + 112, static_cast<uint32_t>(t.errorMilli));
    put32(p + 116, static_cast<uint32_t>(t.ratioMilli));
    put32(p + 120, t.durationMs);
    put32(p + 124, static_cast<uint32_t>(t.referenceRpmMilli));
    put32(p + 128, static_cast<uint32_t>(t.expectedCprMilli));
    put32(p + 132, static_cast<uint32_t>(t.encoderPulsesMilli));
}
inline bool decode(const uint8_t* p, size_t size, BenchTelemetry& output) {
    if (!validHeader(p, size, 3, kBenchTelemetrySize) || !get32(p + 8) ||
        p[20] > 6 || p[21] > 3 || (p[22] & ~uint8_t(15)) || p[23] > 2 ||
        p[107] > 3 || (p[106] > 1 && p[106] != 255) ||
        !std::memchr(p + 60, 0, 40)) return false;
    BenchTelemetry t;
    t.session = get32(p + 8); t.sequence = get32(p + 12); t.uptimeMs = get32(p + 16);
    t.state = p[20]; t.wheel = p[21]; t.flags = p[22]; t.resultStatus = p[23];
    for (unsigned i = 0; i < 4; ++i) {
        t.counts[i] = signedCount(get32(p + 24 + 4 * i));
        t.edges[i] = get32(p + 40 + 4 * i);
    }
    t.duty = signed16(p + 56); t.indexEdges = get16(p + 58);
    if (t.duty < -1000 || t.duty > 1000) return false;
    for (unsigned i = 0; i < 40 && p[60 + i]; ++i) {
        if (p[60 + i] < 32 || p[60 + i] > 126) return false;
        t.fault[i] = static_cast<char>(p[60 + i]);
    }
    t.delta = signedCount(get32(p + 100)); t.turns = get16(p + 104);
    t.direction = p[106] == 255 ? -1 : static_cast<int8_t>(p[106]);
    t.resultWheel = p[107];
    t.cprMilli = signedCount(get32(p + 108));
    t.errorMilli = signedCount(get32(p + 112));
    t.ratioMilli = signedCount(get32(p + 116)); t.durationMs = get32(p + 120);
    t.referenceRpmMilli = signedCount(get32(p + 124));
    t.expectedCprMilli = signedCount(get32(p + 128));
    t.encoderPulsesMilli = signedCount(get32(p + 132));
    if (t.cprMilli < 0 || t.ratioMilli < 0 || t.referenceRpmMilli < 0 ||
        t.expectedCprMilli < 0 || t.encoderPulsesMilli < 0 || t.turns > 50) return false;
    output = t;
    return true;
}
}  // namespace wire
