#pragma once
#include "esp_now.h"

constexpr int WIFI_STA = 1;
struct MockWiFi {
    void persistent(bool) {}
    void setAutoReconnect(bool) {}
    bool mode(int) { return mock_radio::error == 0; }
    bool disconnect(bool, bool) { return true; }
};
extern MockWiFi WiFi;
