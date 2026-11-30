#include <wb_wifi_reg.h>
#include "agv_core.h"

void setup() {
    agv_hw_init();
    wb_wifi_reg_begin("AGV_WIFI_MASTER", AGV_WIFI_SSID, AGV_WIFI_PASS, AGV_WIFI_CH, AGV_WIFI_PORT);
    Serial.begin(115200);
    Serial.printf("WIFI_MASTER_READY SSID=%s IP=%s TCP=%d\n",
        AGV_WIFI_SSID, WiFi.softAPIP().toString().c_str(), AGV_WIFI_PORT);
}

void loop() {
    wb_wifi_reg_poll();
    uint32_t nowMs = millis();
    uint32_t lastWr = wb_wifi_reg_last_write_ms();
    uint32_t ageMs = (lastWr == 0) ? 9999UL : (nowMs - lastWr);
    *AGV_REG_AGE = ageMs;
    *AGV_REG_STATS = wb_wifi_reg_connected() ? 1UL : 0UL;
    uint8_t fsm = FSM_IDLE_SAFE;
    agv_hw_step(nowMs, lastWr > 0, ageMs, fsm);
}
