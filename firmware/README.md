# ESP32 Firmware Libraries & Templates (`firmware/`)

Header-only C++ libraries under `firmware/libraries/` (automatically passed to `arduino-cli` via `--libraries firmware/libraries` by [core/builder.m](../core/builder.m)) and minimal starter sketches under `firmware/templates/`.

Written for **ESP32-WROOM-32** with **Arduino-ESP32 Core 3.x (ESP-IDF 5.x)**.

## Libraries (`firmware/libraries/`)

- [libraries/serial_register/serial_register.h](libraries/serial_register/serial_register.h) — Non-blocking USB UART register server (`STATUS`, `R`, `W`, `D`), `mailbox_pointer(idx)`, and `serial_register_last_write_ms()`.
- [libraries/esp_now_link/esp_now_link.h](libraries/esp_now_link/esp_now_link.h) — ESP-NOW 68-byte plain-integer `EspNowPacket` peer link using Core 3.x callback signatures.
- [libraries/wifi_register/wifi_register.h](libraries/wifi_register/wifi_register.h) — SoftAP TCP (`192.168.4.1`) register server exposing `STATUS`, `R`, `W`, `D`.

## Starter Templates (`firmware/templates/`)

| Sketch | Purpose | Example |
|---|---|---|
| [templates/blink.ino](templates/blink.ino) | `GPIO2` blink (1 Hz) to verify compile/upload | `command_line('flash', 'firmware/templates/blink.ino', 'COM8')` |
| [templates/serial_register_node.ino](templates/serial_register_node.ino) | Minimal serial register server (`115200` baud) | `command_line('flash', 'firmware/templates/serial_register_node.ino', 'COM8')` |
