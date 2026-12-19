// PC USB-C radio bridge: forwards MATLAB serial mailbox writes (460800 baud) to robot_node over ESP-NOW.
// Stops forwarding after VEHICLE_HOST_WATCHDOG_MS (120 ms) without a host write so the robot faults safely.
#include <stdio.h>
#include <serial_register.h>
#include <esp_now_link.h>
#include "vehicle_pins.h"
#include "vehicle_mailbox.h"
#include "esp_mac.h"
#include "esp_timer.h"

#ifndef VEHICLE_HOST_WATCHDOG_MS
#define VEHICLE_HOST_WATCHDOG_MS 120
#endif

// Protects telemetry/timestamp updates written from the Wi-Fi ESP-NOW receive callback.
static portMUX_TYPE gBridgeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t gLastRxMs = 0;
static uint32_t gTxSeq = 0, gLastSendMs = 0, gLastHostWrSeen = 0;
static int32_t  gLastMode = 1, gLastLeft = 0, gLastRight = 0;
static char     gNodeTag[48];

static void on_robot_reply(const EspNowPacket& packet, const uint8_t* sourceMac) {
    (void)sourceMac;
    int64_t nowUs = esp_timer_get_time();
    portENTER_CRITICAL(&gBridgeMux);
    VEHICLE_MAILBOX->encoderLeft  = packet.telemetryWords[0];
    VEHICLE_MAILBOX->encoderRight = packet.telemetryWords[1];
    VEHICLE_MAILBOX->ultrasonicMm = packet.telemetryWords[2];
    VEHICLE_MAILBOX->fsmState     = packet.telemetryWords[3];
    VEHICLE_MAILBOX->posXMm       = packet.telemetryWords[4];
    VEHICLE_MAILBOX->posYMm       = packet.telemetryWords[5];
    VEHICLE_MAILBOX->thetaMrad    = packet.telemetryWords[6];
    VEHICLE_MAILBOX->velocityMms  = packet.telemetryWords[7];
    VEHICLE_MAILBOX->buttonOne    = packet.telemetryWords[8];
    VEHICLE_MAILBOX->buttonTwo    = packet.telemetryWords[9];

    // Unsolicited fault beacons send echoTransmitUs == 0 so RTT is only updated on real round-trips.
    if (packet.echoTransmitUs > 0 && nowUs >= packet.echoTransmitUs) {
        VEHICLE_MAILBOX->rttUs = (uint32_t)(nowUs - packet.echoTransmitUs);
        gLastRxMs = millis();
    }
    portEXIT_CRITICAL(&gBridgeMux);
}

// Transmit immediately on a fresh MATLAB write, or keep-alive every 30 ms while host link is fresh.
static void forward_command_if_due(uint32_t nowMs) {
    uint32_t hostWr = serial_register_last_write_ms();
    bool hostFresh = (hostWr > 0) && ((nowMs - hostWr) <= VEHICLE_HOST_WATCHDOG_MS);

    int32_t resetFlag = VEHICLE_MAILBOX->resetFlag;
    int32_t mode      = VEHICLE_MAILBOX->commandMode;
    int32_t leftPct   = VEHICLE_MAILBOX->commandLeftPct;
    int32_t rightPct  = VEHICLE_MAILBOX->commandRightPct;
    bool cmdChanged   = (resetFlag == 1) || (mode != gLastMode) || (leftPct != gLastLeft) || (rightPct != gLastRight);

    if (hostFresh && (hostWr != gLastHostWrSeen || cmdChanged || (nowMs - gLastSendMs >= 30))) {
        gLastHostWrSeen = hostWr;
        gLastMode       = mode;
        gLastLeft       = leftPct;
        gLastRight      = rightPct;
        gLastSendMs     = nowMs;

        EspNowPacket pkt = {};
        pkt.sequenceNumber  = ++gTxSeq;
        pkt.commandWords[0] = resetFlag;
        pkt.commandWords[1] = mode;
        pkt.commandWords[2] = leftPct;
        pkt.commandWords[3] = rightPct;
        pkt.echoTransmitUs  = esp_timer_get_time();
        esp_now_link_send(pkt);

        // Clear one-shot reset flag once forwarded so keep-alives do not reset twice.
        if (resetFlag == 1) {
            VEHICLE_MAILBOX->resetFlag = 0;
        }
    }
}

void setup() {
    vehicle_mailbox_init_defaults();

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

    VEHICLE_MAILBOX->linkAgeMs      = (lastRx == 0) ? 9999UL : (nowMs - lastRx);
    VEHICLE_MAILBOX->txSuccessCount = esp_now_tx_success_count();
    VEHICLE_MAILBOX->txFailureCount = esp_now_tx_failure_count();
}
