// Single-board tethered USB alternative to master_bridge + robot_node (no ESP-NOW link needed).
#include <serial_register.h>
#include "vehicle_core.h"

void setup() {
    vehicle_hardware_init();
    serial_register_begin("AGV_USB_MASTER", VEHICLE_SERIAL_BAUD);
}

void loop() {
    serial_register_poll();
    uint32_t nowMs = millis();
    uint32_t lastWr = serial_register_last_write_ms();
    // 9999 ms sentinel indicates no host command has arrived yet.
    uint32_t ageMs = (lastWr == 0) ? 9999UL : (nowMs - lastWr);
    VEHICLE_MAILBOX->linkAgeMs = ageMs;
    uint8_t st = STATE_IDLE_SAFE;
    vehicle_hardware_step(nowMs, lastWr > 0, ageMs, st);
}
