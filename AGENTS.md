# AGENTS.md — Repository Architecture & Engineering Rules

This document provides complete, self-contained context for AI coding agents and human contributors working on **Esp32_Workbench** outside any prior conversation.

---

## 1. Repository Purpose

`Esp32_Workbench` is a **MATLAB + ESP32-WROOM-32** register-level hardware workbench and experimental platform developed for the **CUAS Starting Project WS2026 (Green-AGV Rev 5.2a)**. It replaces tethered MATLAB Arduino Support Package polling with deterministic C++ firmware (Arduino-ESP32 Core 3.x / ESP-IDF 5.x), hardware interrupts, and a clean memory-mapped register interface.

---

## 2. Non-Negotiable Architecture Boundaries

1. **Zero Experiment Pollution in `core/`**:
   - `core/` (`esp32_cli.m`, `wb_build.m`, `wb_cfg.m`, `wb_log.m`, `wb_paths.m`, `wb_reg.m`, `wb_serial.m`, `wb_sfr.m`) MUST remain 100% generic ESP32 tooling.
   - **Never** reference `agv_`, `AGV_`, `twin_`, board-specific pin numbers, or experiment paths inside `core/`.
   - **Never** add JSON configuration loaders to `core/` (`wb_sfr.m` is the sole permitted `jsondecode` reader for `databases/esp32_sfr.json`).
   - `test_workbench.m` enforces these invariants with `assert(...)`. Always keep `test_workbench` passing.
2. **Self-Contained Firmware & Experiments**:
   - Every firmware sketch compiles directly with `esp32_cli('compile', ...)` / `wb_build(...)` using standard C++ `#include` headers (`agv_pins.h`, `agv_core.h`, `twin_pins.h`) and shared libraries under `firmware/lib/`.
   - Each experiment under `experiments/<name>/` owns its own `firmware/` and `ui/` folders and adds its own `ui/` path at entry rather than relying on `init_workbench.m`.
3. **Git Hygiene**:
   - `.gitignore` excludes `*.ps1`, `*.pptx`, `decks/`, `build/`, `experiments/*/logs/`, `*.asv`, and `*.bak`. Never commit PowerShell slide-builder scripts, generated `.pptx` decks, build artifacts, or run logs.

---

## 3. Core Memory-Mapped Register Protocol

All workbench firmware nodes communicate with MATLAB via a unified 32-bit ASCII line protocol (`\n` terminated) implemented identically over USB UART (`firmware/lib/wb_serial_reg/wb_serial_reg.h`) and Wi-Fi SoftAP TCP (`firmware/lib/wb_wifi_reg/wb_wifi_reg.h`):

| Command | Firmware Action | Response |
|---|---|---|
| `STATUS` | Handshake & identity check | `ESP32_READY <NODE_TAG> [IP=...]` |
| `R <HEX32>` | Read `*(volatile uint32_t*)addr` | `<8-char uppercase HEX>\n` |
| `W <HEX32> <HEX32>` | Write value, update `_wb_last_write_ms`, read back | `<8-char uppercase HEX>\n` |
| `D <HEX32> <N>` | Burst-read `N` consecutive 32-bit words (`1 <= N <= 64`) | `<HEX0> <HEX1> ... <HEXN-1>\n` |

### Shared RTC Slow Memory Mailbox (`0x50001800` – `0x5000181C`)
Used by `classroom_agv` and `digital_twin` for zero-overhead command/telemetry exchange:
- `0x50001800` (`CMD`): `[31:28] magic` (`0xF` resets pose/encoders/faults) | `[27:24] mode` (FSM request) | `[23:16] aux` (`b0` Front White LED, `b1` Rear Red LED, `b2` Buzzer) | `[15:8] int8 cmdL` (`-100..100`) | `[7:0] int8 cmdR` (`-100..100`).
- `0x50001804` (`TELEM[0]`): `[31:16] int16 encL` | `[15:0] int16 encR`.
- `0x50001808` (`TELEM[1]`): `[31:16] uint16 us_mm` | `[15:8] mask` (`b0=lineR, b1=lineM, b2=lineL, b3=T1, b4=T2, b5=buzzerOn`) | `[7:0] uint8 fsm`.
- `0x5000180C` (`TELEM[2]`): `[31:16] int16 x_mm` | `[15:0] int16 y_mm`.
- `0x50001810` (`TELEM[3]`): `[31:16] int16 theta_mrad` | `[15:0] int16 vel_mms`.
- `0x50001814` (`RTT_US`): ESP-NOW round-trip air time in microseconds.
- `0x50001818` (`AGE_MS`): Milliseconds since last valid reply/command.
- `0x5000181C` (`STATS`): `[31:16] tx_ok` | `[15:0] tx_fail` (or TCP client connected flag in Wi-Fi mode).

---

## 4. Hardware & Platform Invariants

### MATLAB (R2026b Compatible)
- **No `onCleanup` mutating `persistent` state**: Reset `Busy` flags inside explicit `try ... catch ME ... rethrow(ME); end` blocks (as in `wb_serial.m` and `wifi_reg_io.m`).
- **Classic Graphics UI**: Use `figure`, `uipanel`, `uicontrol`, `axes`, `imagesc` rather than `uifigure`/`uilabel`.
- **Structured Logging**: Route all status messages through `wb_log('normal'|'warn'|'error', modTag, stageTag, msg)` with plain text (no raw ANSI escapes).

### ESP32-WROOM-32 & Arduino-ESP32 Core 3.x
- **Core 3.x APIs**: Use `ledcAttach(pin, freq, res)` + `ledcWrite(pin, duty)` (never legacy `ledcSetup`), `wifi_tx_info_t*` in ESP-NOW send callback, `esp_now_recv_info_t*` in ESP-NOW recv callback, and `esp_log_level_set("*", ESP_LOG_NONE)` before starting ASCII serial framing.
- **SMP Concurrency**: Never call `noInterrupts()`/`interrupts()` on dual-core ESP32. Use `IRAM_ATTR`, `portMUX_TYPE` (`portENTER_CRITICAL_ISR` / `portENTER_CRITICAL`), `gpio_get_level()`, and `esp_timer_get_time()`.
- **Silicon Pin Rules (Green-AGV Rev 5.2a)**:
  - Strapping pins: `GPIO0`, `GPIO2` (Motor L rev), `GPIO12` (Motor R fwd — must stay LOW at boot to avoid 1.8 V flash brownout), `GPIO15` (T2 button).
  - Input-only pins (no internal pull-up/down): `GPIO34` (`LINE_L`), `GPIO35` (`LINE_R`).
  - `ADC2` pins cannot use `analogRead()` while Wi-Fi / ESP-NOW is active.
  - `D32` is shared between `SENS_M` and Sensorboard Buzzer (`AGV_BUZZER_EN` in `agv_pins.h` + `Main JP3` / `Sens JP5`).

---

## 5. Verification Commands

Run offline verification in MATLAB after any change to `core/` or `experiments/`:
```matlab
init_workbench;
test_workbench;
```

Run hardware-in-the-loop bench tests when connected to Green-AGV (`COMx` or `'wifi'`):
```matlab
addpath('experiments/classroom_agv/ui');
agv_bench_test('all', 'COM8');
```
