# ESP32 Firmware Libraries & Templates (`firmware/`)

Header-only C++ libraries under `firmware/lib/` (automatically passed to `arduino-cli` via `--libraries firmware/lib` by [core/wb_build.m](../core/wb_build.m)) and minimal starter sketches under `firmware/templates/`.

Written for **ESP32-WROOM-32** with **Arduino-ESP32 Core 3.x (ESP-IDF 5.x)**.

## Libraries (`firmware/lib/`)

### `wb_serial_reg.h`
Path: [lib/wb_serial_reg/wb_serial_reg.h](lib/wb_serial_reg/wb_serial_reg.h)

Non-blocking ASCII register server over USB UART:
- `wb_serial_reg_begin(nodeTag, baud)`: sets `esp_log_level_set("*", ESP_LOG_NONE)`, starts `Serial`, drains stale bytes, and prints `ESP32_READY <nodeTag>\n`.
- `wb_serial_reg_poll()`: reads available serial bytes into a 128-byte line buffer (ignoring `\r`) and executes complete `\n`-terminated commands.
- `wb_serial_reg_last_write_ms()`: returns `millis()` of the last `W` command, useful for host-timeout watchdogs.

Commands:
- `STATUS` -> `ESP32_READY <nodeTag>`
- `R <HEX32>` -> `<8-digit HEX>` (volatile 32-bit read)
- `W <HEX32> <HEX32>` -> `<8-digit HEX>` (volatile 32-bit write + read-back)
- `D <HEX32> <N>` -> `N` space-separated 32-bit hex words (`1 <= N <= 64`)

### `wb_espnow_link.h`
Path: [lib/wb_espnow_link/wb_espnow_link.h](lib/wb_espnow_link/wb_espnow_link.h)

ESP-NOW peer link wrapper using Arduino-ESP32 Core 3.x callback signatures (`wifi_tx_info_t*` and `esp_now_recv_info_t*`):

```cpp
struct __attribute__((packed)) WbEspNowPkt {
    uint32_t seq;        // Sequence counter
    uint32_t word0;      // 32-bit command/control word
    uint32_t telem[4];   // 4 x 32-bit telemetry payload words
    int64_t  echoTxUs;   // Sender timestamp (esp_timer_get_time) for RTT measurement
}; // 32 bytes
```

- `wb_espnow_begin(channel, peerMac, rxCb)`: puts Wi-Fi in `WIFI_STA`, locks the given channel, initializes ESP-NOW, registers TX/RX callbacks, and adds the peer (broadcast `FF:FF:FF:FF:FF:FF` or unicast MAC).
- `wb_espnow_send(pkt)`: sends one 32-byte `WbEspNowPkt`.
- Tracks `_wb_tx_ok` and `_wb_tx_fail` counters from the send callback.

### `wb_wifi_reg.h`
Path: [lib/wb_wifi_reg/wb_wifi_reg.h](lib/wb_wifi_reg/wb_wifi_reg.h)

SoftAP TCP register server implementing the same `STATUS` / `R` / `W` / `D` protocol over Wi-Fi for single-board setups without a USB serial bridge:
- `wb_wifi_reg_begin(nodeTag, ssid, pass, channel, port)`: starts a SoftAP (`192.168.4.1`, Wi-Fi sleep disabled) and a `WiFiServer` with `setNoDelay(true)`.
- `wb_wifi_reg_poll()`: accepts one active TCP client at a time (replacing any previous client on reconnect) and processes incoming lines.
- `wb_wifi_reg_last_write_ms()` and `wb_wifi_reg_connected()`: expose host write freshness and client state.

## Starter Templates (`firmware/templates/`)

| Sketch | Purpose | Example |
|---|---|---|
| [templates/blank.ino](templates/blank.ino) | `GPIO2` blink (1 Hz) to verify compile/upload | `esp32_cli('flash', 'firmware/templates/blank.ino', 'COM8')` |
| [templates/serial_reg_node.ino](templates/serial_reg_node.ino) | Minimal serial register server (`115200` baud) | `esp32_cli('flash', 'firmware/templates/serial_reg_node.ino', 'COM8')` then `esp32_cli('connect', 'COM8')` |
