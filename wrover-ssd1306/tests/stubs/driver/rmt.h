#pragma once

#include <cassert>
#include <cstdint>

using esp_err_t = int;
using gpio_num_t = int;
enum rmt_channel_t { RMT_CHANNEL_0 };
constexpr int ESP_OK = 0;
constexpr int ESP_ERR_TIMEOUT = 1;
constexpr int ESP_FAIL = 2;
constexpr int RMT_IDLE_LEVEL_LOW = 0;
struct rmt_item32_t {
    unsigned level0 = 0, duration0 = 0, level1 = 0, duration1 = 0;
};
struct rmt_config_t {
    gpio_num_t gpio_num;
    rmt_channel_t channel;
    unsigned clk_div;
    struct Tx {
        bool idle_output_en;
        int idle_level;
    } tx_config;
};
inline rmt_config_t RMT_DEFAULT_CONFIG_TX(gpio_num_t pin, rmt_channel_t channel) {
    return {pin, channel, 80, {false, 1}};
}
namespace mock_rmt {
static int configResult = ESP_OK, installResult = ESP_OK;
static int waitResult = ESP_OK, writeResult = ESP_OK;
static unsigned configurations = 0, installs = 0, writes = 0;
static const rmt_item32_t* pending = nullptr;
inline void reset() {
    configResult = installResult = waitResult = writeResult = ESP_OK;
    configurations = installs = writes = 0;
    pending = nullptr;
}
}  // namespace mock_rmt
inline int rmt_config(const rmt_config_t* config) {
    ++mock_rmt::configurations;
    assert(config->gpio_num == 2 && config->channel == RMT_CHANNEL_0);
    assert(config->clk_div == 2 && config->tx_config.idle_output_en);
    assert(config->tx_config.idle_level == RMT_IDLE_LEVEL_LOW);
    return mock_rmt::configResult;
}
inline int rmt_driver_install(rmt_channel_t, unsigned buffer, int flags) {
    ++mock_rmt::installs;
    assert(buffer == 0 && flags == 0);
    return mock_rmt::installResult;
}
inline int rmt_wait_tx_done(rmt_channel_t, unsigned ticks) {
    assert(ticks == 0);
    return mock_rmt::waitResult;
}
inline int rmt_write_items(rmt_channel_t, const rmt_item32_t* items, int count, bool wait) {
    assert(count == 25 && !wait);
    ++mock_rmt::writes;
    mock_rmt::pending = items;  // Intentionally do not copy: test buffer lifetime.
    return mock_rmt::writeResult;
}
