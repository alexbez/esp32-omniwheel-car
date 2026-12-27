#pragma once

#include "Config.h"

#include <Adafruit_SSD1306.h>
#include <Wire.h>

// One short I2C transaction per loop. Never call the inherited display(): its
// full 1024-byte transfer would block the motor-control task for about 25 ms.
// The framebuffer remains immutable until all chunks have been transferred.
class Oled : public Adafruit_SSD1306 {
 public:
    Oled() : Adafruit_SSD1306(128, 64, &Wire, -1,
                              config::kOledClockHz, config::kOledClockHz) {}

    bool beginDisplay() {
        if (!Wire.begin(config::kOledSda, config::kOledScl,
                        config::kOledClockHz)) return false;
        Wire.setTimeOut(config::kOledTimeoutMs);
        Wire.beginTransmission(config::kOledAddress);
        if (Wire.endTransmission() != 0) return false;
        ready_ = begin(SSD1306_SWITCHCAPVCC, config::kOledAddress, false, false);
        setTextSize(1);
        setTextColor(SSD1306_WHITE);
        setTextWrap(false);  // Exactly eight rows of at most 21 characters.
        return ready_;
    }

    bool startFrame() {
        if (!ready_ || pending_) return false;
        clearDisplay();
        setCursor(0, 0);
        return true;
    }

    void commit() {
        if (!ready_ || pending_) return;
        offset_ = 0;
        addressed_ = false;
        pending_ = true;
    }

    void pump() {
        if (!ready_ || !pending_) return;
        const size_t remaining = kFrameSize - offset_;
        const size_t size = remaining < kChunkSize ? remaining : kChunkSize;
        Wire.beginTransmission(config::kOledAddress);
        if (!addressed_) {
            // Horizontal addressing: columns 0..127 and pages 0..7.
            const uint8_t commands[] = {0x00, 0x21, 0, 127, 0x22, 0, 7};
            Wire.write(commands, sizeof(commands));
        } else {
            Wire.write(static_cast<uint8_t>(0x40));
            Wire.write(getBuffer() + offset_, size);
        }
        if (Wire.endTransmission() != 0) {
            // Disable a missing/stuck screen, rather than retrying on every loop.
            ready_ = pending_ = false;
            return;
        }
        if (!addressed_) addressed_ = true;
        else {
            offset_ += size;
            if (offset_ == kFrameSize) pending_ = false;
        }
    }

 private:
    static constexpr size_t kChunkSize = 16;
    static constexpr size_t kFrameSize = 128 * 64 / 8;
    bool ready_ = false;
    bool pending_ = false;
    bool addressed_ = false;
    size_t offset_ = 0;
};
