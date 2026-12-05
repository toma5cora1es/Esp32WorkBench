#pragma once
#if !defined(ARDUINO_ARCH_ESP32)
#error "esp_now_link.h requires an ESP32 target."
#endif

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

struct __attribute__((packed)) EspNowPacket {
    uint32_t sequenceNumber;
    uint32_t commandWord;
    uint32_t telemetryWords[4];
    int64_t  echoTransmitUs;
};

typedef void (*EspNowReceiveCallback)(const EspNowPacket& packet, const uint8_t* sourceMac);

static EspNowReceiveCallback _esp_now_user_rx = nullptr;
static volatile uint32_t _esp_now_tx_ok = 0;
static volatile uint32_t _esp_now_tx_fail = 0;
static uint8_t _esp_now_peer_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline uint32_t esp_now_tx_success_count() {
    return _esp_now_tx_ok;
}

inline uint32_t esp_now_tx_failure_count() {
    return _esp_now_tx_fail;
}

inline void _esp_now_on_sent(const wifi_tx_info_t* txInfo, esp_now_send_status_t status) {
    (void)txInfo;
    if (status == ESP_NOW_SEND_SUCCESS) {
        _esp_now_tx_ok++;
    } else {
        _esp_now_tx_fail++;
    }
}

inline void _esp_now_on_receive(const esp_now_recv_info_t* rxInfo, const uint8_t* data, int length) {
    if (length != (int)sizeof(EspNowPacket) || _esp_now_user_rx == nullptr) {
        return;
    }
    EspNowPacket packet;
    memcpy(&packet, data, sizeof(packet));
    _esp_now_user_rx(packet, rxInfo->src_addr);
}

inline bool esp_now_link_begin(uint8_t channel, const uint8_t peerMac[6], EspNowReceiveCallback rxCallback) {
    memcpy(_esp_now_peer_mac, peerMac, 6);
    _esp_now_user_rx = rxCallback;

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        return false;
    }

    esp_now_register_send_cb(_esp_now_on_sent);
    esp_now_register_recv_cb(_esp_now_on_receive);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, _esp_now_peer_mac, 6);
    peer.channel = channel;
    peer.encrypt = false;
    peer.ifidx = WIFI_IF_STA;
    return esp_now_add_peer(&peer) == ESP_OK;
}

inline bool esp_now_link_send(const EspNowPacket& packet) {
    return esp_now_send(_esp_now_peer_mac, (const uint8_t*)&packet, sizeof(packet)) == ESP_OK;
}
