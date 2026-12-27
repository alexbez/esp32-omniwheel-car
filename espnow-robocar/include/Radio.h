#pragma once

#include "LinkConfig.h"
#include "Protocol.h"

#include <Arduino.h>
#include <esp_now.h>

struct RadioEvent {
    uint32_t at = 0;
    size_t size = 0;
    uint8_t data[wire::kMaxSize] = {};
};

// No motor, display or Serial work is performed by Wi-Fi callbacks.
class Radio {
 public:
    bool begin(bool bridge);
    bool send(const uint8_t* data, size_t size, uint32_t now);
    bool pop(RadioEvent& event);
    bool takeOverflow();
    bool ready() const { return ready_; }
    bool stalled(uint32_t now);
    void printIdentity() const;

 private:
    static Radio* instance_;
    static void received(const uint8_t* mac, const uint8_t* data, int size);
    static void sent(const uint8_t* mac, esp_now_send_status_t status);
    static constexpr unsigned kCapacity = 8;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    RadioEvent queue_[kCapacity];
    unsigned head_ = 0, tail_ = 0;
    bool overflow_ = false, busy_ = false, ready_ = false;
    uint32_t sentAt_ = 0;
    uint8_t peer_[6] = {}, local_[6] = {};
};

inline uint32_t newSession() {
    uint32_t value;
    do { value = esp_random(); } while (!value);
    return value;
}
