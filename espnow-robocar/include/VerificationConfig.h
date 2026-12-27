#pragma once

#include <cstdint>

namespace verification_config {
// Explicit bench-only opt-ins. Neither setting changes the driving calibration.
constexpr bool kPoweredTestsEnabled = false;
constexpr bool kOutputIndexEnabled = false;
constexpr uint8_t kDeadmanPin = 0;  // External button to GND; release during boot.
constexpr uint8_t kIndexOrStopPin = 15;  // External stop OR index, 10k pull-up to 3V3.

constexpr uint32_t kHeartbeatMs = 300;
constexpr uint32_t kLoopGapMs = 100;
constexpr uint32_t kStationaryMs = 1000;
constexpr uint32_t kDwellMs = 1000;
constexpr uint32_t kReleaseMs = 50;
constexpr uint32_t kAuthorizationMs = 15000;
constexpr uint32_t kTrialMs = 90000;
constexpr uint32_t kManualMs = 600000;
constexpr uint32_t kStartupProgressMs = 2000;
constexpr uint32_t kProgressMs = 1000;
constexpr uint32_t kIndexTimeoutMs = 15000;
constexpr uint32_t kMinIndexMs = 250;
// Raw pulse-rate sanity limit, not an independent RPM measurement.
constexpr uint32_t kMaxEdgesPerSecond = 3500;
constexpr float kMaxDuty = 0.25f;
constexpr float kDutyPerSecond = 0.25f;
constexpr float kTolerancePercent = 0.5f;
constexpr float kEncoderPulsesPerMotorRev = 11.0f;
constexpr unsigned kMaxTurns = 50;
static_assert(!kPoweredTestsEnabled || kOutputIndexEnabled,
              "Powered verification requires an independent output index");
}  // namespace verification_config
