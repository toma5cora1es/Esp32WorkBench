#include <stdio.h>
#include <wb_serial_reg.h>
#include <wb_espnow_link.h>
#include "agv_core.h"

static volatile uint32_t gLastCmdMs = 0;
static volatile bool     gLinkSeen = false, gReplyPending = false;
static volatile int64_t  gPendingEchoUs = 0;
static volatile uint32_t gPendingSeq = 0;
static uint32_t gLastUsbWr = 0, gLastBeaconMs = 0;
static uint8_t  gPrevFsm = FSM_IDLE_SAFE;
static char     gNodeTag[48];

static void on_master_cmd(const WbEspNowPkt& pkt, const uint8_t* srcMac) {
    (void)srcMac;
    *AGV_REG_CMD = pkt.word0;
    gLastCmdMs = millis();
    gLinkSeen = true;
    gPendingEchoUs = pkt.echoTxUs;
    gPendingSeq = pkt.seq;
    gReplyPending = true;
}

void setup() {
    agv_hw_init();
    const uint8_t peerMac[6] = AGV_PEER_MAC;
    wb_espnow_begin(AGV_ESPNOW_CH, peerMac, on_master_cmd);
    snprintf(gNodeTag, sizeof(gNodeTag), "AGV_SLAVE_%s", WiFi.macAddress().c_str());
    wb_serial_reg_begin(gNodeTag, AGV_SERIAL_BAUD);
}

void loop() {
    wb_serial_reg_poll();
    uint32_t nowMs = millis();
    uint32_t usbWr = wb_serial_reg_last_write_ms();
    if (usbWr != gLastUsbWr) {
        gLastUsbWr = usbWr;
        gLastCmdMs = usbWr;
        gLinkSeen = true;
    }

    uint32_t ageMs = gLinkSeen ? (nowMs - gLastCmdMs) : 9999UL;
    uint8_t fsm = gPrevFsm;
    if (agv_hw_step(nowMs, gLinkSeen, ageMs, fsm)) {
        if (fsm == FSM_WATCHDOG_FAULT && (gPrevFsm != FSM_WATCHDOG_FAULT || (nowMs - gLastBeaconMs >= 150UL))) {
            gLastBeaconMs = nowMs;
            WbEspNowPkt rep = {};
            rep.seq = gPendingSeq;
            rep.word0 = *AGV_REG_CMD;
            for (int i = 0; i < 4; i++) rep.telem[i] = AGV_REG_TELEM[i];
            wb_espnow_send(rep);
        }
        gPrevFsm = fsm;
    }

    if (gReplyPending) {
        gReplyPending = false;
        WbEspNowPkt rep = {};
        rep.seq = gPendingSeq;
        rep.word0 = *AGV_REG_CMD;
        for (int i = 0; i < 4; i++) rep.telem[i] = AGV_REG_TELEM[i];
        rep.echoTxUs = gPendingEchoUs;
        wb_espnow_send(rep);
    }
}
