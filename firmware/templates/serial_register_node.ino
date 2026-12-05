// Minimal USB UART register server (115200 baud) for direct register inspection from MATLAB.
#include <serial_register.h>

void setup() {
    serial_register_begin("SERIAL_REGISTER_NODE", 115200);
}

void loop() {
    serial_register_poll();
}
