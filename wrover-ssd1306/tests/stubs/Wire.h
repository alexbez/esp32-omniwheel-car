#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

class TwoWire {
 public:
    bool beginOk = true;
    uint8_t error = 0;
    int sda = -1;
    int scl = -1;
    uint32_t clock = 0;
    uint16_t timeout = 0;
    uint8_t address = 0;
    std::vector<std::vector<uint8_t>> packets;
    std::vector<uint8_t> packet;

    bool begin(int data, int clockPin, uint32_t frequency) {
        sda = data;
        scl = clockPin;
        clock = frequency;
        return beginOk;
    }
    void setTimeOut(uint16_t ms) { timeout = ms; }
    void beginTransmission(uint8_t addr) {
        address = addr;
        packet.clear();
    }
    size_t write(uint8_t value) {
        packet.push_back(value);
        return 1;
    }
    size_t write(const uint8_t* data, size_t size) {
        packet.insert(packet.end(), data, data + size);
        return size;
    }
    uint8_t endTransmission() {
        packets.push_back(packet);
        return error;
    }
};

extern TwoWire Wire;
