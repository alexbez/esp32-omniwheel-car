#pragma once

#include <Wire.h>
#include <algorithm>

constexpr uint8_t SSD1306_SWITCHCAPVCC = 2;
constexpr uint16_t SSD1306_WHITE = 1;

// Host stand-in for the library framebuffer. Transport behavior is tested
// against the real project adapter; the actual library is compiled by PlatformIO.
class Adafruit_SSD1306 {
 public:
    bool allocationOk = true;
    Adafruit_SSD1306(uint8_t, uint8_t, TwoWire*, int8_t, uint32_t, uint32_t) {}
    bool begin(uint8_t, uint8_t, bool, bool) { return allocationOk; }
    void setTextSize(uint8_t) {}
    void setTextColor(uint16_t) {}
    void setTextWrap(bool) {}
    void setCursor(int16_t, int16_t) {}
    void clearDisplay() { std::fill(buffer_, buffer_ + sizeof(buffer_), 0); }
    uint8_t* getBuffer() { return buffer_; }

 private:
    uint8_t buffer_[1024] = {};
};
