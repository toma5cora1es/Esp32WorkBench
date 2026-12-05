// PC USB-C radio bridge: forwards MATLAB serial mailbox writes (460800 baud) to robot_node over ESP-NOW.
// Stops forwarding after VEHICLE_HOST_WATCHDOG_MS (120 ms) without a host write so the robot faults safely.
#include <stdio.h>
#include <serial_register.h>
#include <esp_now_link.h>
#include "vehicle_pins.h"
#include "esp_mac.h"
#include "esp_timer.h"

#ifndef VEHICLE_HOST_WATCHDOG_MS
#define VEHICLE_HOST_WATCHDOG_MS 120
#endif

static volatile uint32_t* const REG_COMMAND = mailbox_pointer(0);
static volatile uint32_t* const REG_TELEM   = mailbox_pointer(1);
static volatile uint32_t* const REG_RTT     = mailbox_pointer(5);
static volatile uint32_t* const REG_AGE     = mailbox_pointer(6);
static volatile uint32_t* const REG_STATS   = mailbox_pointer(7);

// Protects telemetry/timestamp updates written from the Wi-Fi ESP-NOW receive callback.
static portMUX_TYPE gBridgeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t gLastRxMs = 0;
static uint32_t gTxSeq = 0, gLastCmdSent = 0, gLastSendMs = 0, gLastHostWrSeen = 0;
static char gNodeTag[48];

static void on_robot_reply(const EspNowPacket& packet, const uint8_t* sourceMac) {
    (void)sourceMac;
    int64_t nowUs = esp_timer_get_time();
    portENTER_CRITICAL(&gBridgeMux);
    for (int i = 0; i < 4; i++) {
        REG_TELEM[i] = packet.telemetryWords[i];
    }
    // Unsolicited fault beacons send echoTransmitUs == 0 so RTT is only updated on real round-trips.
    if (packet.echoTransmitUs > 0 && nowUs >= packet.echoTransmitUs) {
        *REG_RTT = (uint32_t)(nowUs - packet.echoTransmitUs);
        gLastRxMs = millis();
    }
    portEXIT_CRITICAL(&gBridgeMux);
}

// Transmit immediately on a fresh MATLAB write, or keep-alive every 30 ms while host link is fresh.
static void forward_command_if_due(uint32_t nowMs) {
    uint32_t hostWr = serial_register_last_write_ms();
    bool hostFresh = (hostWr > 0) && ((nowMs - hostWr) <= VEHICLE_HOST_WATCHDOG_MS);
    uint32_t cmd = *REG_COMMAND;

    if (hostFresh && (hostWr != gLastHostWrSeen || cmd != gLastCmdSent || (nowMs - gLastSendMs >= 30))) {
        gLastHostWrSeen = hostWr;
        gLastCmdSent = cmd;
        gLastSendMs = nowMs;

        EspNowPacket pkt = {};
        pkt.sequenceNumber = ++gTxSeq;
        pkt.commandWord = cmd;
        pkt.echoTransmitUs = esp_timer_get_time();
        esp_now_link_send(pkt);
    }
}

void setup() {
    *REG_COMMAND = 0x11000000UL;
    for (int i = 0; i < 4; i++) REG_TELEM[i] = 0;
    *REG_RTT = 0;
    *REG_AGE = 9999; // sentinel until the first robot reply arrives
    *REG_STATS = 0;

    const uint8_t peerMac[6] = VEHICLE_PEER_MAC;
    esp_now_link_begin(VEHICLE_ESP_NOW_CHANNEL, peerMac, on_robot_reply);

    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(gNodeTag, sizeof(gNodeTag), "AGV_MASTER_%02X:%02X:%02X:%02X:%02X:%02X",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    serial_register_begin(gNodeTag, VEHICLE_SERIAL_BAUD);
}

void loop() {
    serial_register_poll();

    uint32_t nowMs = millis();
    forward_command_if_due(nowMs);

    portENTER_CRITICAL(&gBridgeMux);
    uint32_t lastRx = gLastRxMs;
    portEXIT_CRITICAL(&gBridgeMux);

    *REG_AGE = (lastRx == 0) ? 9999 : (nowMs - lastRx);
    *REG_STATS = ((esp_now_tx_success_count() & 0xFFFFUL) << 16) | (esp_now_tx_failure_count() & 0xFFFFUL);
}
