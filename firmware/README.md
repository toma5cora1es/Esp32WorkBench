# Reusable ESP32 Firmware Libraries & Templates (`firmware/`)

`firmware/` contains experiment-agnostic C++ header-only libraries (automatically passed to `arduino-cli` via `--libraries firmware/lib` by [core/wb_build.m](../core/wb_build.m)) and minimal starter sketches.

All headers target **ESP32-WROOM-32** with **Arduino-ESP32 Core 3.x (ESP-IDF 5.x)**.

---

## 1. Library Reference (`firmware/lib/`)

### 1.1 `wb_serial_reg.h` — USB Serial ASCII Register Server
Location: [lib/wb_serial_reg/wb_serial_reg.h](lib/wb_serial_reg/wb_serial_reg.h)

Turns any ESP32 sketch into a non-blocking, memory-mapped register server over USB UART:
- `wb_serial_reg_begin(nodeTag, baud)`: Silences ESP-IDF diagnostic UART logs (`esp_log_level_set("*", ESP_LOG_NONE)`), initializes `Serial`, flushes boot garbage, and emits `ESP32_READY <nodeTag>\n`.
- `wb_serial_reg_poll()`: Non-blocking line parser called every `loop()` iteration (128-byte buffer, ignores `\r`, dispatches on `\n`).
- `wb_serial_reg_last_write_ms()`: Returns `millis()` of the most recent `W` command — used by safety watchdogs (`agv_master_bridge.ino`, `agv_robot_node.ino`, `agv_usb_master.ino`) to detect a stalled host PC.

**Supported Commands:**
- `STATUS` → `ESP32_READY <nodeTag>`
- `R <HEX32>` → `<8-digit HEX>` (volatile 32-bit read)
- `W <HEX32> <HEX32>` → `<8-digit HEX>` (volatile 32-bit write + immediate read-back)
- `D <HEX32> <N>` → `N` space-separated 32-bit hex words (`1 <= N <= 64`)

### 1.2 `wb_espnow_link.h` — Low-Latency ESP-NOW Peer Link
Location: [lib/wb_espnow_link/wb_espnow_link.h](lib/wb_espnow_link/wb_espnow_link.h)

Header-only wrapper for connectionless 802.11 vendor action frames (Arduino-ESP32 Core 3.x callback signatures: `wifi_tx_info_t*` and `esp_now_recv_info_t*`):

```cpp
struct __attribute__((packed)) WbEspNowPkt {
    uint32_t seq;        // Monotonic sequence counter
    uint32_t word0;      // Primary 32-bit command register (0x50001800)
    uint32_t telem[4];   // 4-word telemetry payload (0x50001804..0x50001810)
    int64_t  echoTxUs;   // Master esp_timer_get_time() echoed back for microsecond air-RTT
}; // Total: 32 bytes
```

- `wb_espnow_begin(channel, peerMac, rxCb)`: Sets `WIFI_STA`, locks fixed Wi-Fi channel (e.g. Ch 6), initializes ESP-NOW, registers TX/RX callbacks, and adds the peer (broadcast `FF:FF:FF:FF:FF:FF` or unicast MAC).
- `wb_espnow_send(pkt)`: Transmits a 32-byte `WbEspNowPkt` frame.
- Tracks `_wb_tx_ok` and `_wb_tx_fail` counters for live link quality diagnostics (`0x5000181C`).

### 1.3 `wb_wifi_reg.h` — SoftAP TCP Register Server
Location: [lib/wb_wifi_reg/wb_wifi_reg.h](lib/wb_wifi_reg/wb_wifi_reg.h)

Drop-in wireless replacement for `wb_serial_reg.h` when operating with a single ESP32 (no USB master bridge):
- `wb_wifi_reg_begin(nodeTag, ssid, pass, channel, port)`: Starts an ESP32 SoftAP (`192.168.4.1`, Wi-Fi sleep disabled) and a `WiFiServer` with `setNoDelay(true)` (Nagle disabled for low latency).
- `wb_wifi_reg_poll()`: Accepts single active TCP client and executes the **exact same** `STATUS`, `R`, `W`, `D` ASCII protocol.
- `wb_wifi_reg_last_write_ms()` & `wb_wifi_reg_connected()`: Expose host freshness and link state to firmware watchdogs.

---

## 2. Starter Templates (`firmware/templates/`)

| Sketch | Purpose | How to Flash & Test |
|---|---|---|
| [templates/blank.ino](templates/blank.ino) | Minimal LED blink (`GPIO2` @ 1 Hz) for verifying `arduino-cli` + `esptool` upload | `esp32_cli('flash', 'firmware/templates/blank.ino', 'COM8')` |
| [templates/serial_reg_node.ino](templates/serial_reg_node.ino) | Minimal register server node (`115200` baud) for direct SFR / RTC RAM inspection | `esp32_cli('flash', 'firmware/templates/serial_reg_node.ino', 'COM8')` then `esp32_cli('connect', 'COM8')` |
