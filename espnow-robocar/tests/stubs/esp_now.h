#pragma once
#include <cstddef>
#include <cstdint>

constexpr int ESP_OK = 0;
constexpr unsigned ESP_NOW_KEY_LEN = 16;
enum wifi_interface_t { WIFI_IF_STA };
enum esp_now_send_status_t { ESP_NOW_SEND_SUCCESS, ESP_NOW_SEND_FAIL };
using esp_now_recv_cb_t = void (*)(const uint8_t*, const uint8_t*, int);
using esp_now_send_cb_t = void (*)(const uint8_t*, esp_now_send_status_t);
struct esp_now_peer_info_t {
    uint8_t peer_addr[6] = {}, lmk[16] = {};
    uint8_t channel = 0;
    wifi_interface_t ifidx = WIFI_IF_STA;
    bool encrypt = false;
};
namespace mock_radio {
extern int error;
extern unsigned sends;
extern bool pmkSet;
extern uint8_t local[6];
extern esp_now_peer_info_t peer;
extern esp_now_recv_cb_t recv;
extern esp_now_send_cb_t sent;
}
inline int esp_now_init() { return mock_radio::error; }
inline int esp_now_set_pmk(const uint8_t*) {
    mock_radio::pmkSet = true;
    return mock_radio::error;
}
inline int esp_now_add_peer(const esp_now_peer_info_t* peer) {
    mock_radio::peer = *peer;
    return mock_radio::error;
}
inline int esp_now_register_recv_cb(esp_now_recv_cb_t cb) {
    mock_radio::recv = cb;
    return mock_radio::error;
}
inline int esp_now_register_send_cb(esp_now_send_cb_t cb) {
    mock_radio::sent = cb;
    return mock_radio::error;
}
inline int esp_now_send(const uint8_t*, const uint8_t*, size_t) {
    ++mock_radio::sends;
    return mock_radio::error;
}
