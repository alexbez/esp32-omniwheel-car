#pragma once
#include "esp_now.h"
#include <cstring>

constexpr int WIFI_SECOND_CHAN_NONE = 0;
inline int esp_wifi_set_channel(uint8_t, int) { return mock_radio::error; }
inline int esp_wifi_get_mac(wifi_interface_t, uint8_t* output) {
    std::memcpy(output, mock_radio::local, 6);
    return mock_radio::error;
}
