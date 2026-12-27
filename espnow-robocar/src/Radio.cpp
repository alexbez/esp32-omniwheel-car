#include "Radio.h"

#include <WiFi.h>
#include <esp_wifi.h>
#include <cstring>

Radio* Radio::instance_ = nullptr;

void Radio::printIdentity() const {
    Serial.printf("Wi-Fi STA MAC: %02X:%02X:%02X:%02X:%02X:%02X | channel %u\n",
                  local_[0], local_[1], local_[2], local_[3], local_[4], local_[5],
                  link_config::kChannel);
}

bool Radio::begin(bool bridge) {
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    if (!WiFi.mode(WIFI_STA)) return false;
    WiFi.disconnect(false, false);
    if (esp_wifi_set_channel(link_config::kChannel, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
        esp_wifi_get_mac(WIFI_IF_STA, local_) != ESP_OK) return false;
    printIdentity();  // Available even before provisioning.
    if (!link_config::configured()) {
        Serial.println("LINK UNCONFIGURED: run tools/provision_link.py and rebuild both boards.");
        return false;
    }
    const uint8_t* expected = bridge ? private_link::kBridgeMac : private_link::kCarMac;
    if (std::memcmp(local_, expected, 6)) {
        Serial.println("Local STA MAC does not match provisioned board role.");
        return false;
    }
    std::memcpy(peer_, bridge ? private_link::kCarMac : private_link::kBridgeMac, 6);
    if (esp_now_init() != ESP_OK) return false;
    if (esp_now_set_pmk(private_link::kPmk) != ESP_OK) return false;
    esp_now_peer_info_t peer{};
    std::memcpy(peer.peer_addr, peer_, 6);
    std::memcpy(peer.lmk, private_link::kLmk, ESP_NOW_KEY_LEN);
    peer.channel = link_config::kChannel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = true;
    instance_ = this;
    ready_ = esp_now_add_peer(&peer) == ESP_OK &&
             esp_now_register_recv_cb(received) == ESP_OK &&
             esp_now_register_send_cb(sent) == ESP_OK;
    return ready_;
}

void Radio::received(const uint8_t* mac, const uint8_t* data, int size) {
    Radio* self = instance_;
    if (!self || !mac || !data || std::memcmp(mac, self->peer_, 6) ||
        (size != static_cast<int>(wire::kCommandSize) &&
         size != static_cast<int>(wire::kTelemetrySize) &&
         size != static_cast<int>(wire::kBenchTelemetrySize))) return;
    const uint32_t at = millis();
    portENTER_CRITICAL(&self->mux_);
    const unsigned next = (self->head_ + 1) % kCapacity;
    if (next == self->tail_) self->overflow_ = true;
    else {
        auto& slot = self->queue_[self->head_];
        slot.at = at;
        slot.size = static_cast<size_t>(size);
        std::memcpy(slot.data, data, slot.size);
        self->head_ = next;
    }
    portEXIT_CRITICAL(&self->mux_);
}

void Radio::sent(const uint8_t* mac, esp_now_send_status_t) {
    Radio* self = instance_;
    if (!self || !mac || std::memcmp(mac, self->peer_, 6)) return;
    portENTER_CRITICAL(&self->mux_);
    self->busy_ = false;
    portEXIT_CRITICAL(&self->mux_);
}

bool Radio::send(const uint8_t* data, size_t size, uint32_t now) {
    if (!ready_ || !data ||
        (size != wire::kCommandSize && size != wire::kTelemetrySize &&
         size != wire::kBenchTelemetrySize)) return false;
    portENTER_CRITICAL(&mux_);
    const bool blocked = busy_;
    if (!blocked) { busy_ = true; sentAt_ = now; }
    portEXIT_CRITICAL(&mux_);
    if (blocked) return false;  // No accumulating queue of stale commands.
    if (esp_now_send(peer_, data, size) == ESP_OK) return true;
    portENTER_CRITICAL(&mux_);
    busy_ = false;
    portEXIT_CRITICAL(&mux_);
    return false;
}

bool Radio::stalled(uint32_t now) {
    portENTER_CRITICAL(&mux_);
    const bool result = busy_ && now - sentAt_ > link_config::kSendTimeoutMs;
    portEXIT_CRITICAL(&mux_);
    return result;  // Do not reuse an in-flight slot on an ambiguous late callback.
}

bool Radio::pop(RadioEvent& event) {
    portENTER_CRITICAL(&mux_);
    const bool available = head_ != tail_;
    if (available) {
        event = queue_[tail_];
        tail_ = (tail_ + 1) % kCapacity;
    }
    portEXIT_CRITICAL(&mux_);
    return available;
}

bool Radio::takeOverflow() {
    portENTER_CRITICAL(&mux_);
    const bool result = overflow_;
    overflow_ = false;
    portEXIT_CRITICAL(&mux_);
    return result;
}
