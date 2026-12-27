#pragma once

#include <cstddef>
#include <cstdint>

// Generated locally by tools/provision_link.py, never committed.
#ifdef ROBOCAR_LINK_CONFIG_HEADER
#include ROBOCAR_LINK_CONFIG_HEADER
#elif __has_include("PrivateLinkConfig.h")
#include "PrivateLinkConfig.h"
#else
namespace private_link {
constexpr uint8_t kBridgeMac[6] = {};
constexpr uint8_t kCarMac[6] = {};
constexpr uint8_t kPmk[16] = {};
constexpr uint8_t kLmk[16] = {};
}  // namespace private_link
#endif

namespace link_config {
constexpr uint8_t kChannel = 1;
constexpr uint32_t kCommandPeriodMs = 20;
constexpr uint32_t kRadioTimeoutMs = 150;
constexpr uint32_t kControllerTimeoutMs = 250;
constexpr uint32_t kTelemetryPeriodMs = 100;
constexpr uint32_t kTelemetryTimeoutMs = 500;
constexpr uint32_t kSendTimeoutMs = 100;

inline bool nonzero(const uint8_t* bytes, size_t size) {
    uint8_t any = 0;
    for (size_t i = 0; i < size; ++i) any |= bytes[i];
    return any != 0;
}
inline bool unicast(const uint8_t* mac) {
    return nonzero(mac, 6) && !(mac[0] & 1);
}
inline bool configured() {
    if (!unicast(private_link::kBridgeMac) || !unicast(private_link::kCarMac) ||
        !nonzero(private_link::kPmk, 16) || !nonzero(private_link::kLmk, 16))
        return false;
    bool different = false;
    for (unsigned i = 0; i < 6; ++i)
        different = different || private_link::kBridgeMac[i] != private_link::kCarMac[i];
    return different;
}
static_assert(kChannel >= 1 && kChannel <= 11, "Choose a legal shared Wi-Fi channel");
}  // namespace link_config
