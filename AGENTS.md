# AGENTS.md — Repository Architecture & Engineering Rules

This document provides complete, self-contained context for AI coding agents and human contributors working on **Esp32_Workbench** outside any prior conversation.

---

## 1. Repository Purpose

`Esp32_Workbench` is a **MATLAB + ESP32-WROOM-32** register-level hardware workbench and experimental platform developed for the **CUAS Starting Project WS2026 (Green-AGV Rev 5.2a)**. Firmware is written in deterministic C++ (Arduino-ESP32 Core 3.x / ESP-IDF 5.x) compiled via `arduino-cli`, and MATLAB drives the hardware through a unified 32-bit ASCII line protocol.

---

## 2. Non-Negotiable Architecture Boundaries

1. **Zero Experiment Pollution in `core/`**:
   - `core/` (`builder.m`, `command_line.m`, `configuration.m`, `logger.m`, `paths.m`, `register_map.m`, `registers.m`, `serial_link.m`) MUST remain 100% generic ESP32 tooling.
   - **Never** reference `agv_`, `AGV_`, `vehicle_`, `VEHICLE_`, `digital_twin_`, `twin_`, `TWIN_`, board-specific pin numbers, or experiment paths inside `core/`.
   - **Never** add JSON configuration loaders to `core/` (`register_map.m` is the sole permitted `jsondecode` reader for `databases/esp32_registers.json`).
   - `test_workbench.m` enforces these invariants with `assert(...)`. Always keep `test_workbench` passing.
2. **Concise Human-Readable Naming Standard**:
   - Use full, readable words without cryptic abbreviations (`command_line`, `serial_link`, `register_map`, `vehicle_pins`, `room_mapper`) while keeping names concise.
   - Every MATLAB `.m` file basename MUST be `<= 63` characters and match its primary function name.
   - Avoid naming local variables the same as `core/` functions (`builder`, `command_line`, `configuration`, `logger`, `paths`, `register_map`, `registers`, `serial_link`).
3. **Self-Contained Firmware & Experiments**:
   - Every firmware sketch compiles directly with `command_line('compile', ...)` / `builder(...)` using standard C++ `#include` headers and shared libraries under `firmware/libraries/`.
   - Each experiment under `experiments/<name>/` owns its own `firmware/` and `interface/` folders and adds its own `interface/` path at entry rather than relying on `initialize_workbench.m`.
4. **Git Hygiene**:
   - `.gitignore` excludes `*.ps1`, `*.pptx`, `decks/`, `build/`, `experiments/*/logs/`, `*.asv`, and `*.bak`. Never commit PowerShell slide-builder scripts, generated `.pptx` decks, build artifacts, or run logs.

---

## 3. Core Memory-Mapped Register Protocol

All workbench firmware nodes communicate with MATLAB via a unified 32-bit ASCII line protocol (`\n` terminated) implemented identically over USB UART (`firmware/libraries/serial_register/serial_register.h`) and Wi-Fi SoftAP TCP (`firmware/libraries/wifi_register/wifi_register.h`):

| Command | Firmware Action | Response |
|---|---|---|
| `STATUS` | Handshake & connectivity check | `ESP32_READY <NODE_TAG> [IP=...]` |
| `R <HEX32>` | Volatile 32-bit read | `<8-char uppercase HEX>\n` |
| `W <HEX32> <HEX32>...` | Atomic volatile write of 1..16 consecutive 32-bit words, update timestamp, read back | `<HEX0> [HEX1 ...]\n` |
| `D <HEX32> <N>` | Burst-read `N` consecutive 32-bit words (`1 <= N <= 64`) | `<HEX0> <HEX1> ... <HEXN-1>\n` |

### Shared RTC Slow Memory Mailbox (`0x50001800` – `0x50001844`)
- `classroom_vehicle` uses plain 32-bit signed/unsigned integers (one variable per register, zero bit-shifting, defined in `vehicle_mailbox.h`):
  - Commands (`0x50001800`–`0x5000180C`): `resetFlag`, `commandMode`, `commandLeftPct`, `commandRightPct`.
  - Telemetry (`0x50001810`–`0x50001834`): `encoderLeft`, `encoderRight`, `ultrasonicMm`, `fsmState`, `posXMm`, `posYMm`, `thetaMrad`, `velocityMms`, `buttonOne`, `buttonTwo`.
  - Link Diagnostics (`0x50001838`–`0x50001844`): `rttUs`, `linkAgeMs`, `txSuccessCount`, `txFailureCount`.
- `digital_twin` uses its own isolated 5-word layout at `0x50001800`–`0x50001810`.

---

## 4. Hardware & MATLAB Invariants

- **No `onCleanup` mutating `persistent` state**: Reset `Busy` flags inside explicit `try ... catch ME ... rethrow(ME); end` blocks.
- **Classic Graphics UI**: Use `figure`, `uipanel`, `uicontrol`, `axes`, `imagesc` rather than `uifigure`/`uilabel`.
- **Structured Logging**: Route all status messages through `logger('normal'|'warning'|'error', moduleTag, stageTag, message)` with plain text (no raw ANSI escapes).
- **ESP32-WROOM-32 (Core 3.x)**: Use `ledcAttach`/`ledcWrite`, Core 3.x ESP-NOW callbacks (`wifi_tx_info_t*`, `esp_now_recv_info_t*`), `esp_log_level_set("*", ESP_LOG_NONE)`, `IRAM_ATTR`, `portMUX_TYPE`, `gpio_get_level()`, `esp_timer_get_time()`. Green-AGV Rev 5.2a pins: `GPIO12` (`MOTOR_RIGHT_FORWARD`) must stay LOW at boot; `GPIO34`/`GPIO35` are input-only; `GPIO26` = ultrasonic trigger, `GPIO27` = ultrasonic echo.

---

## 5. Verification Commands

Run offline verification in MATLAB after any change to `core/` or `experiments/`:
```matlab
initialize_workbench;
test_workbench;
```

Run hardware-in-the-loop bench tests when connected to Green-AGV (`COM8` or `'wifi'`):
```matlab
addpath('experiments/classroom_vehicle/interface');
vehicle_bench_test('all', 'COM8');
```
