#include <wb_serial_reg.h>
#include "agv_core.h"

void setup() {
    agv_hw_init();
    wb_serial_reg_begin("AGV_USB_MASTER", AGV_SERIAL_BAUD);
}

void loop() {
    wb_serial_reg_poll();
    uint32_t nowMs = millis();
    uint32_t lastWr = wb_serial_reg_last_write_ms();
    uint32_t ageMs = (lastWr == 0) ? 9999UL : (nowMs - lastWr);
    *AGV_REG_AGE = ageMs;
    uint8_t fsm = FSM_IDLE_SAFE;
    agv_hw_step(nowMs, lastWr > 0, ageMs, fsm);
}
