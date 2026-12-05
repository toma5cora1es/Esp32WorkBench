# AGENTS.md — Repository Architecture & Engineering Rules

This document provides complete, self-contained context for AI coding agents and human contributors working on **Esp32_Workbench** outside any prior conversation.

---

## 1. Repository Purpose

`Esp32_Workbench` is a cross-platform (Windows and Linux) **MATLAB + multi-board** register-level hardware workbench and experimental platform developed for the **CUAS Starting Project WS2026 (Green-AGV Rev 5.2a)** and extended to support:
- **ESP32-WROOM-32** (`esp32:esp32`, 32-bit Xtensa)
- **Arduino Nano ATmega328P** (`arduino:avr`, 8-bit AVR — new and old bootloader)
- **STMicroelectronics Nucleo-F446RE** (`STMicroelectronics:stm32`, 32-bit ARM Cortex-M4)

Firmware is written in deterministic C++ compiled via `arduino-cli`, and MATLAB drives the hardware through a unified ASCII line protocol over USB UART or Wi-Fi TCP.

---

## 2. Non-Negotiable Architecture Boundaries

1. **Zero Experiment Pollution in `core/`**:
   - `core/` (`builder.m`, `command_line.m`, `configuration.m`, `logger.m`, `paths.m`, `register_map.m`, `registers.m`, `serial_link.m`) MUST remain 100% generic workbench tooling.
   - **Never** reference `agv_`, `AGV_`, `vehicle_`, `VEHICLE_`, `digital_twin_`, `twin_`, `TWIN_`, board-specific pin numbers, or experiment paths inside `core/`.
   - **Never** add JSON configuration loaders to `core/` (`register_map.m` is the sole permitted `jsondecode` reader for `databases/*.json`).
   - `test_workbench.m` enforces these invariants with `assert(...)`. Always keep `test_workbench` passing.
2. **Concise Human-Readable Naming Standard**:
   - Use full, readable words without cryptic abbreviations (`command_line`, `serial_link`, `register_map`, `vehicle_pins`, `room_mapper`) while keeping names concise.
   - Every MATLAB `.m` file basename MUST be `<= 63` characters and match its primary function name.
   - Avoid naming local variables the same as `core/` functions (`builder`, `command_line`, `configuration`, `logger`, `paths`, `register_map`, `registers`, `serial_link`).
3. **Self-Contained Firmware & Experiments**:
   - Every firmware sketch compiles directly with `command_line('compile', ...)` / `builder(...)` using standard C++ `#include` headers and shared libraries under `firmware/libraries/`.
   - Each experiment under `experiments/<name>/` owns its own `firmware/` and `interface/` folders and adds its own `interface/` path at entry rather than relying on `initialize_workbench.m`.
4. **Cross-Platform Hygiene (Windows & Linux)**:
   - Use `configuration('normalize_port', port)` rather than `upper(port)` so Linux `/dev/ttyUSB0` / `/dev/ttyACM0` paths preserve case while Windows `com8` normalizes to `COM8`.
   - Prefix external CLI invocations (`arduino-cli`, `nmcli`) with `env -u LD_LIBRARY_PATH` on Linux so MATLAB's bundled `libstdc++`/`libcurl` do not shadow system libraries.
5. **Git Hygiene**:
   - `.gitignore` excludes `*.ps1`, `*.pptx`, `decks/`, `build/`, `experiments/*/logs/`, `*.asv`, and `*.bak`. Never commit PowerShell slide-builder scripts, generated `.pptx` decks, build artifacts, or run logs.

---

## 3. Core Memory-Mapped Register Protocol

All workbench firmware nodes communicate with MATLAB via a unified ASCII line protocol (`\n` terminated) implemented identically over USB UART (`firmware/libraries/serial_register/serial_register.h`, cross-architecture) and Wi-Fi SoftAP TCP (`firmware/libraries/wifi_register/wifi_register.h`, ESP32):

| Command | Firmware Action | Response |
|---|---|---|
| `STATUS` | Handshake, architecture, & connectivity check | `WORKBENCH_READY <NODE_TAG> ARCH=<ESP32\|AVR\|STM32> [IP=...]` |
| `R <HEX32>` | Volatile register read (32-bit ESP32/STM32, 8-bit AVR SFR or 4-byte mailbox word) | `<8-char uppercase HEX>\n` |
| `W <HEX32> <HEX32>` | Volatile write, update timestamp, read back | `<8-char uppercase HEX>\n` |
| `D <HEX32> <N>` | Burst-read `N` consecutive words (`1 <= N <= 64`, stride 4 on ESP32/STM32/mailbox, stride 1 on AVR I/O) | `<HEX0> <HEX1> ... <HEXN-1>\n` |

### Shared Virtual/RTC Mailbox (`0x50001800` – `0x5000181C`)
Mapped to hardware RTC slow memory on ESP32 and an 8-word SRAM mailbox (`serial_register_mailbox`) on AVR and STM32:
- `0x50001800` (`COMMAND`): `[31:28] magic` (`0xF` resets pose/encoders/faults) | `[27:24] mode` | `[23:16] auxiliary` (`b0` Front White LED, `b1` Rear Red LED, `b2` Buzzer) | `[15:8] int8 left` (`-100..100`) | `[7:0] int8 right` (`-100..100`).
- `0x50001804` (`TELEMETRY[0]`): `[31:16] int16 encoderLeft` | `[15:0] int16 encoderRight`.
- `0x50001808` (`TELEMETRY[1]`): `[31:16] uint16 ultrasonicMillimeters` | `[15:8] mask` (`b0=lineR, b1=lineM, b2=lineL, b3=T1, b4=T2, b5=buzzerOn`) | `[7:0] uint8 fsm`.
- `0x5000180C` (`TELEMETRY[2]`): `[31:16] int16 xMillimeters` | `[15:0] int16 yMillimeters`.
- `0x50001810` (`TELEMETRY[3]`): `[31:16] int16 thetaMilliradians` | `[15:0] int16 velocityMillimetersPerSecond`.
- `0x50001814` (`RTT_US`), `0x50001818` (`AGE_MS`), `0x5000181C` (`STATS`).

---

## 4. Hardware & MATLAB Invariants

- **No `onCleanup` mutating `persistent` state**: Reset `Busy` flags inside explicit `try ... catch ME ... rethrow(ME); end` blocks.
- **Classic Graphics UI**: Use `figure`, `uipanel`, `uicontrol`, `axes`, `imagesc` rather than `uifigure`/`uilabel`.
- **Structured Logging**: Route all status messages through `logger('normal'|'warning'|'error', moduleTag, stageTag, message)` with plain text (no raw ANSI escapes).
- **ESP32-WROOM-32 (Core 3.x)**: Use `ledcAttach`/`ledcWrite`, Core 3.x ESP-NOW callbacks (`wifi_tx_info_t*`, `esp_now_recv_info_t*`), `esp_log_level_set("*", ESP_LOG_NONE)`, `IRAM_ATTR`, `portMUX_TYPE`, `gpio_get_level()`, `esp_timer_get_time()`. Green-AGV Rev 5.2a pins: `GPIO12` (`MOTOR_RIGHT_FORWARD`) must stay LOW at boot; `GPIO34`/`GPIO35` are input-only; `GPIO26` = ultrasonic trigger, `GPIO27` = ultrasonic echo; `GPIO32` shared between middle line sensor and buzzer (`VEHICLE_BUZZER_ENABLED`).
- **STM32 Nucleo-F446RE**: Never overwrite whole `GPIOA_MODER` (pins `PA2`/`PA3` are `USART2` ST-LINK serial); use read-modify-write via `command_line('bits', 'GPIOA_MODER', 'MODER5', 1)`. MassStorage (`NOD_F446RE`) is the default uploader; SWD (`STM32CubeProgrammer`) is optional when `uploadProtocol` is configured accordingly.
- **Arduino Nano (ATmega328P)**: Requires 1.8–2.0 s post-connect DTR reset drain before sending `STATUS`.

---

## 5. Verification Commands

Run offline verification in MATLAB after any change to `core/` or `experiments/`:
```matlab
initialize_workbench;
test_workbench;
```

Run hardware-in-the-loop bench tests when connected to Green-AGV (`COM8`, `/dev/ttyUSB0`, or `'wifi'`):
```matlab
addpath('experiments/classroom_vehicle/interface');
vehicle_bench_test('all', 'COM8');
```
