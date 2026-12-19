// Single-board Wi-Fi SoftAP TCP (:3333) controller alternative to serial/ESP-NOW.
#include <wifi_register.h>
#include "vehicle_core.h"

void setup() {
    vehicle_hardware_init();
    wifi_register_begin("AGV_WIFI_MASTER", VEHICLE_WIFI_SSID, VEHICLE_WIFI_PASSWORD, VEHICLE_WIFI_CHANNEL, VEHICLE_WIFI_PORT);
    // USB Serial here only prints the AP IP banner; all register traffic goes over TCP.
    Serial.begin(115200);
    Serial.printf("WIFI_MASTER_READY SSID=%s IP=%s TCP=%d\n",
        VEHICLE_WIFI_SSID, WiFi.softAPIP().toString().c_str(), VEHICLE_WIFI_PORT);
}

void loop() {
    wifi_register_poll();
    uint32_t nowMs = millis();
    uint32_t lastWr = wifi_register_last_write_ms();
    // 9999 ms sentinel indicates no TCP write has arrived yet.
    uint32_t ageMs = (lastWr == 0) ? 9999UL : (nowMs - lastWr);
    VEHICLE_MAILBOX->linkAgeMs      = ageMs;
    VEHICLE_MAILBOX->txSuccessCount = wifi_register_is_connected() ? 1UL : 0UL;
    VEHICLE_MAILBOX->txFailureCount = 0UL;
    uint8_t st = STATE_IDLE_SAFE;
    vehicle_hardware_step(nowMs, lastWr > 0, ageMs, st);
}
