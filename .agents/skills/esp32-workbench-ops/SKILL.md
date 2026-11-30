---
name: esp32-workbench-ops
description: Safe PowerShell repository workflows, MATLAB R2026b scripting, and ESP32 Arduino-Core 3.x (ESP-IDF 5.x) hardware/firmware rules for Esp32_Workbench.
---

# ESP32 Workbench PowerShell & Architecture Skill

Use this skill whenever modifying files via PowerShell, editing MATLAB `core/` or `experiments/`, or updating ESP32 firmware in `Esp32_Workbench`.

## 1. Mandatory PowerShell 5.1 File-Editing Rules
1. **Single-Quoted Here-Strings Only**: Never embed C++, MATLAB, or JS inside double-quoted `"..."` PowerShell strings (`\"` and `\n` fail in PS). Always use `@' ... '@` single-quoted here-strings.
2. **UTF-8 Without BOM**: Always write files with `[System.Text.UTF8Encoding]::new($false)` and Unix LF (`$txt -replace "`r`n","`n"`) so `arduino-cli`, `bash`, and parsers never choke on BOMs.
3. **Interactive Console Safety**: Never place `else` on a new line after `}` when generating pasteable PowerShell snippets. Put `} else {` on the same line or use guarded `if` blocks.
4. **Post-Write Verification**: After any `.Replace(...)`, assert `$content.Contains($expectedToken)` and throw immediately if the replacement did not match.
5. **Local Slide Scripts Ignored**: `.gitignore` ignores `*.ps1`, `*.pptx`, and `decks/`. Keep presentation builders local and never commit them to git.

## 2. Clean Repository Boundaries (Zero Core Pollution)
- `core/`: Pure generic ESP32 modules (`esp32_cli.m`, `wb_build.m`, `wb_cfg.m`, `wb_log.m`, `wb_paths.m`, `wb_reg.m`, `wb_serial.m`, `wb_sfr.m`). **Never** add project-specific (`agv_`, `AGV_`, `twin_`) references or JSON config files inside `core/` (only `wb_sfr.m` reads `databases/esp32_sfr.json`).
- `firmware/lib/`: Reusable, experiment-agnostic C++ headers (`wb_serial_reg.h`, `wb_espnow_link.h`, `wb_wifi_reg.h`) auto-linked by `wb_build.m`.
- `experiments/<name>/`: Self-contained `firmware/` (with plain C++ pin headers like `agv_pins.h` or `twin_pins.h`) and isolated `ui/` MATLAB code.
- `test_workbench.m`: Offline assert suite enforcing core isolation, build log parsing, AGV codec/report math, and digital twin maps.

## 3. MATLAB R2026b Hard Rules
1. **No `onCleanup` on `persistent` Variables**: Modifying a `persistent` struct inside an `onCleanup` closure causes workspace destruction errors and permanent mutex locks. Always use `try ... catch ME, busy = false; rethrow(ME); end`.
2. **Classic Graphics Over `uicomponents`**: Prefer native `figure` + `uipanel` + `uicontrol` + `axes` + `imagesc` (`WindowKeyPressFcn`, `CloseRequestFcn`) over `uifigure`/`uilabel` to avoid R2026b component resolution failures.
3. **Logging**: Route all diagnostic output through `wb_log('normal'|'warn'|'error', modTag, stageTag, msg)`. Never print raw ANSI escapes inside MATLAB Desktop.

## 4. ESP32-WROOM-32 & Arduino-Core 3.x Firmware Rules
1. **Core 3.x APIs**: Use `ledcAttach(pin, freq, res)` + `ledcWrite(pin, duty)`, `wifi_tx_info_t*` + `esp_now_recv_info_t*`, and `#include "esp_log.h"` with `esp_log_level_set("*", ESP_LOG_NONE)`.
2. **SMP Concurrency**: Never call `noInterrupts()`/`interrupts()` in `loop()` on dual-core ESP32; use `IRAM_ATTR`, `portMUX_TYPE` (`portENTER_CRITICAL_ISR` / `portENTER_CRITICAL`), `gpio_get_level()`, and `esp_timer_get_time()`.
3. **`.ino` Preprocessor**: Avoid `template<...>` functions above `IRAM_ATTR` ISRs in `.ino` files; use explicit wrapper functions.
4. **Silicon Pin Rules (Green-AGV Rev 5.2a)**: `GPIO34..39` are input-only (no pull-up/down); `GPIO0/2/12/15` are strapping pins (`GPIO12` HIGH causes 1.8 V flash brownout); `ADC2` cannot `analogRead()` during Wi-Fi/ESP-NOW.
