# Firmware Libraries & Templates (`firmware/`)

Header-only C++ libraries under `firmware/libraries/` (automatically passed to `arduino-cli` via `--libraries firmware/libraries` by [core/builder.m](../core/builder.m)) and minimal starter sketches under `firmware/templates/`.

- `serial_register`, `blink.ino`, and `serial_register_node.ino` support **ESP32-WROOM-32**, **Arduino Nano (ATmega328P)**, and **STM32 Nucleo-F446RE**.
- `esp_now_link` and `wifi_register` target **ESP32-WROOM-32** (Arduino-ESP32 Core 3.x) and fail compilation cleanly with `#error` on non-ESP32 targets.

## Libraries (`firmware/libraries/`)

- [libraries/serial_register/serial_register.h](libraries/serial_register/serial_register.h) — Non-blocking USB UART register server (`STATUS`, `R`, `W`, `D`) outputting `WORKBENCH_READY <tag> ARCH=<ESP32|AVR|STM32>`. Exposes `mailbox_pointer(idx)` (`0x50001800..0x5000181C`) and `serial_register_last_write_ms()`, validates 4-byte alignment on ARM (`ERR_UNALIGNED_ADDRESS`), and uses an 8-word SRAM mailbox on AVR/STM32.
- [libraries/esp_now_link/esp_now_link.h](libraries/esp_now_link/esp_now_link.h) — *(ESP32 only)* ESP-NOW 32-byte `EspNowPacket` peer link using Core 3.x callback signatures.
- [libraries/wifi_register/wifi_register.h](libraries/wifi_register/wifi_register.h) — *(ESP32 only)* SoftAP TCP (`192.168.4.1`) register server exposing `STATUS`, `R`, `W`, `D`.

## Starter Templates (`firmware/templates/`)

| Sketch | Purpose | Example |
|---|---|---|
| [templates/blink.ino](templates/blink.ino) | Built-in LED blink (1 Hz) on all 3 boards | `command_line('flash', 'firmware/templates/blink.ino', 'COM8')` |
| [templates/serial_register_node.ino](templates/serial_register_node.ino) | Minimal serial register server (`115200` baud) on all 3 boards | `command_line('flash', 'firmware/templates/serial_register_node.ino', 'COM7')` |
