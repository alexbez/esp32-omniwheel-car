#include "Radio.h"
#include <WiFi.h>
#include <cassert>
#include <cstring>
#include <iostream>

uint32_t mockMillis = 0;
MockSerial Serial;
MockWiFi WiFi;
namespace mock_radio {
int error = 0;
unsigned sends = 0;
bool pmkSet = false;
uint8_t local[6] = {};
esp_now_peer_info_t peer;
esp_now_recv_cb_t recv = nullptr;
esp_now_send_cb_t sent = nullptr;
}

int main() {
    assert(link_config::configured());
    std::memcpy(mock_radio::local, private_link::kBridgeMac, 6);
    Radio radio;
    assert(radio.begin(true) && radio.ready());
    assert(mock_radio::pmkSet && mock_radio::peer.encrypt);
    assert(mock_radio::peer.channel == link_config::kChannel);
    assert(!std::memcmp(mock_radio::peer.peer_addr, private_link::kCarMac, 6));

    uint8_t bytes[wire::kMaxSize] = {};
    uint8_t stranger[6] = {2, 1, 2, 3, 4, 5};
    RadioEvent event;
    mock_radio::recv(stranger, bytes, wire::kTelemetrySize);
    mock_radio::recv(private_link::kCarMac, bytes, 0);
    mock_radio::recv(private_link::kCarMac, bytes, wire::kMaxSize + 1);
    assert(!radio.pop(event));
    for (unsigned n = 0; n < 8; ++n) {
        mockMillis = 100 + n;
        bytes[0] = n;
        mock_radio::recv(private_link::kCarMac, bytes, wire::kTelemetrySize);
    }
    assert(radio.takeOverflow() && !radio.takeOverflow());
    for (unsigned n = 0; n < 7; ++n) {
        assert(radio.pop(event));
        assert(event.size == wire::kTelemetrySize && event.at == 100 + n);
        assert(event.data[0] == n);
    }
    assert(!radio.pop(event));
    // Queue wraps without overwriting pending events.
    mock_radio::recv(private_link::kCarMac, bytes, wire::kCommandSize);
    assert(radio.pop(event) && event.size == wire::kCommandSize);
    mock_radio::recv(private_link::kCarMac, bytes, wire::kBenchTelemetrySize);
    assert(radio.pop(event) && event.size == wire::kBenchTelemetrySize);

    assert(!radio.send(nullptr, wire::kCommandSize, 0));
    assert(!radio.send(bytes, 0, 0));
    assert(radio.send(bytes, wire::kCommandSize, 0));
    assert(!radio.send(bytes, wire::kCommandSize, 1));
    assert(mock_radio::sends == 1 && !radio.stalled(100) && radio.stalled(101));
    mock_radio::sent(stranger, ESP_NOW_SEND_SUCCESS);
    assert(!radio.send(bytes, wire::kCommandSize, 2));  // Wrong peer cannot free TX.
    mock_radio::sent(private_link::kCarMac, ESP_NOW_SEND_FAIL);
    assert(radio.send(bytes, wire::kCommandSize, UINT32_MAX - 20));
    assert(!radio.stalled(20) && radio.stalled(81));  // Millis rollover.
    mock_radio::sent(private_link::kCarMac, ESP_NOW_SEND_SUCCESS);
    mock_radio::error = 1;
    assert(!radio.send(bytes, wire::kCommandSize, 200));
    mock_radio::error = 0;
    assert(radio.send(bytes, wire::kCommandSize, 201));  // Immediate error frees slot.
    mock_radio::sent(private_link::kCarMac, ESP_NOW_SEND_SUCCESS);
    assert(radio.send(bytes, wire::kBenchTelemetrySize, 202));
    mock_radio::sent(private_link::kCarMac, ESP_NOW_SEND_SUCCESS);

    Radio wrongRole;
    assert(!wrongRole.begin(false) && !wrongRole.ready());
    assert(!wrongRole.send(bytes, wire::kCommandSize, 0));
    Radio failed;
    mock_radio::error = 1;
    assert(!failed.begin(true) && !failed.ready());
    mock_radio::error = 0;
    std::memcpy(mock_radio::local, private_link::kCarMac, 6);
    Radio car;
    assert(car.begin(false) && car.ready());
    assert(!std::memcmp(mock_radio::peer.peer_addr, private_link::kBridgeMac, 6));
    std::cout << "PASS: radio peer filtering, encrypted setup, queue bounds, backpressure/failures\n";
}
