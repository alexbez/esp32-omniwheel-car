#pragma once

#include <cstdint>

namespace config {
constexpr uint8_t kControllerAddress[6] = {0x8C, 0x41, 0xF2, 0xAE, 0xE2, 0xB9};

// One external WS2812 (GRB, 800 kHz). GPIO2 must stay LOW/floating at boot.
constexpr bool kStatusLedEnabled = true;
constexpr uint8_t kStatusLedPin = 2;
constexpr uint8_t kStatusLedBrightness = 24;  // Maximum channel value, 0..255.

constexpr uint8_t kOledSda = 21;
constexpr uint8_t kOledScl = 22;
constexpr uint8_t kOledAddress = 0x3C;  // Use 0x3D if selected on the OLED PCB.
constexpr uint32_t kOledClockHz = 400000;
constexpr uint16_t kOledTimeoutMs = 3;

// Measure A-rising-edge counts over one OUTPUT shaft revolution.
// Assumes 11 A pulses/motor revolution; verify counts before unlocking.
constexpr float kGearRatio = 103.0f;
constexpr float kCountsPerWheelRev = 11.0f * kGearRatio;
constexpr bool kCalibrationConfirmed = false;

constexpr uint32_t kControlPeriodUs = 20000;  // 50 Hz
constexpr uint32_t kMaxControlGapUs = 100000;
constexpr uint32_t kInputTimeoutMs = 250;
constexpr uint32_t kReversalCoastMs = 100;
constexpr uint32_t kFeedbackFaultMs = 1000;
constexpr float kMaxRpm = 40.0f;  // Deliberately below the nominal 60 RPM.
constexpr float kRatedRpm = 60.0f;
constexpr float kAccelerationRpmPerSecond = 45.0f;
constexpr float kDeadzone = 0.12f;
constexpr float kMaxDuty = 0.65f;
constexpr uint32_t kPwmHz = 20000;
constexpr uint8_t kPwmBits = 10;

struct Wheel {
    const char* name;
    uint8_t in1;
    uint8_t in2;
    uint8_t encoderA;
    uint8_t encoderB;
    int motorSign;
    int encoderSign;
    float kp;
    float ki;
    float kd;
    float kf;
};

// Wheel order: front left, front right, rear left, rear right.
// Motor and encoder signs must be commissioned independently.
// WROVER reserves GPIO16/17 for PSRAM and does not expose GPIO37/38.
// GPIO34/35/36/39 are input-only; GPIO5 is an SDIO-slave strapping pin.
constexpr Wheel kWheels[4] = {
    {"FL", 25, 26, 36, 18, +1, +1, 0.012f, 0.020f, 0.0002f, 1.0f / kRatedRpm},
    {"FR", 27, 32, 39, 19, +1, +1, 0.012f, 0.020f, 0.0002f, 1.0f / kRatedRpm},
    {"RL", 33, 13, 34,  4, +1, +1, 0.012f, 0.020f, 0.0002f, 1.0f / kRatedRpm},
    {"RR", 14, 23, 35,  5, +1, +1, 0.012f, 0.020f, 0.0002f, 1.0f / kRatedRpm},
};

constexpr bool calibrated() {
    return kCalibrationConfirmed && kCountsPerWheelRev > 0.0f;
}
static_assert(kMaxRpm > 0 && kMaxRpm <= kRatedRpm, "Invalid RPM limit");
static_assert(kMaxDuty > 0 && kMaxDuty <= 1, "Invalid duty limit");
}  // namespace config
