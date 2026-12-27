#pragma once
#include <cstddef>
#include <cstdint>

using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
extern uint32_t mockMillis;
inline uint32_t millis() { return mockMillis; }
inline uint32_t esp_random() { return 7; }
struct MockSerial {
    template <typename... Args> void printf(const char*, Args...) {}
    void println(const char*) {}
};
extern MockSerial Serial;
