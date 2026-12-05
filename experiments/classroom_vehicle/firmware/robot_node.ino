// On-board Green-AGV robot node: executes commands arriving via ESP-NOW or direct USB serial.
#include <stdio.h>
#include <serial_register.h>
#include <esp_now_link.h>
#include "vehicle_core.h"
#include "esp_mac.h"

static volatile uint32_t gLastCmdMs = 0;
static volatile bool     gLinkSeen = false, gReplyPending = false;
static volatile int64_t  gPendingEchoUs = 0;
static volatile uint32_t gPendingSeq = 0;
static uint32_t gLastSerialWr = 0, gLastBeaconMs = 0;
static uint8_t  gPrevState = STATE_IDLE_SAFE;
static char     gNodeTag[48];

static void on_master_cmd(const EspNowPacket& packet, const uint8_t* sourceMac) {
    (void)sourceMac;
    *VEHICLE_REG_COMMAND = packet.commandWord;
    gLastCmdMs = millis();
    gLinkSeen = true;
    gPendingEchoUs = packet.echoTransmitUs;
    gPendingSeq = packet.sequenceNumber;
    // Defer ESP-NOW reply to loop() instead of transmitting inside the Wi-Fi RX callback.
    gReplyPending = true;
}

static void send_telemetry_reply(int64_t echoUs) {
    EspNowPacket rep = {};
    rep.sequenceNumber = gPendingSeq;
    rep.commandWord = *VEHICLE_REG_COMMAND;
    for (int i = 0; i < 4; i++) rep.telemetryWords[i] = VEHICLE_REG_TELEMETRY[i];
    rep.echoTransmitUs = echoUs;
    esp_now_link_send(rep);
}

void setup() {
    vehicle_hardware_init();
    const uint8_t peerMac[6] = VEHICLE_PEER_MAC;
    esp_now_link_begin(VEHICLE_ESP_NOW_CHANNEL, peerMac, on_master_cmd);
    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(gNodeTag, sizeof(gNodeTag), "AGV_SLAVE_%02X:%02X:%02X:%02X:%02X:%02X",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    serial_register_begin(gNodeTag, VEHICLE_SERIAL_BAUD);
}

void loop() {
    serial_register_poll();

    uint32_t nowMs = millis();
    // Accept direct USB writes too so robot_node can run standalone on a tether.
    uint32_t serialWr = serial_register_last_write_ms();
    if (serialWr != gLastSerialWr) {
        gLastSerialWr = serialWr;
        gLastCmdMs = serialWr;
        gLinkSeen = true;
    }

    uint32_t ageMs = gLinkSeen ? (nowMs - gLastCmdMs) : 9999UL;
    uint8_t st = gPrevState;
    if (vehicle_hardware_step(nowMs, gLinkSeen, ageMs, st)) {
        // Beacon WATCHDOG_FAULT every 150 ms with echoUs=0 so the bridge sees the fault without corrupting RTT.
        if (st == STATE_WATCHDOG_FAULT && (gPrevState != STATE_WATCHDOG_FAULT || (nowMs - gLastBeaconMs >= 150UL))) {
            gLastBeaconMs = nowMs;
            send_telemetry_reply(0);
        }
        gPrevState = st;
    }

    if (gReplyPending) {
        gReplyPending = false;
        send_telemetry_reply(gPendingEchoUs);
    }
}
