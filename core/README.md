# Generic ESP32 Workbench Core (`core/`)

`core/` is the standalone, project-agnostic MATLAB control and build layer of `Esp32_Workbench`. It has **zero dependency** on any specific robot, sensor board, JSON user config, or bench instrument. Every module is plain MATLAB and verified offline by [test_workbench.m](../test_workbench.m).

---

## 1. Design Principles

1. **Strict Isolation**: `init_workbench.m` adds **only** `core/` to the MATLAB path. Experiment code under `experiments/` is never imported or referenced by `core/`.
2. **Fail-Fast Transport**: Serial ports are opened explicitly (never auto-guessed silently), stale handles are cleaned up, and every connection requires an `ESP32_READY` handshake before succeeding.
3. **Zero External JSON Configs**: Toolchain and serial defaults live in plain MATLAB (`wb_cfg.m`). The only JSON file read by `core/` is the compiled Silicon Special Function Register database (`databases/esp32_sfr.json` in `wb_sfr.m`).
4. **Visible Build & Flash Internals**: `wb_build.m` parses verbose `arduino-cli` and `esptool` stdout into structured Phase A (compile/link/size) and Phase B (ROM stub, 4 flash offsets, MD5 verify, RTS reset) logs while maintaining an incremental `.o` build cache.

---

## 2. Module Inventory

| File | Responsibility | Key Entry Points |
|---|---|---|
| [esp32_cli.m](esp32_cli.m) | Thin top-level CLI dispatcher across all core modules | `esp32_cli('scan')`, `connect`, `disconnect`, `status`, `compile`, `flash`, `update`, `sfr`, `read`, `write`, `dump`, `bits`, `cmd`, `log`, `on` |
| [wb_cfg.m](wb_cfg.m) | Plain-MATLAB toolchain & serial defaults | `wb_cfg()` |
| [wb_paths.m](wb_paths.m) | Workspace directory map & path resolution | `wb_paths()`, `wb_paths('sketch', p)`, `wb_paths('resolve', p)`, `wb_paths('rel', p)` |
| [wb_log.m](wb_log.m) | 3-level plain-text structured logger + 1000-line ring buffer | `wb_log('normal'\|'warn'\|'error', mod, stage, msg)`, `set_level`, `get_level`, `history` |
| [wb_serial.m](wb_serial.m) | Multi-port ASCII line serial manager (`STATUS` handshake + busy guard) | `wb_serial('scan'\|'state'\|'connect'\|'disconnect'\|'cmd', ...)` |
| [wb_sfr.m](wb_sfr.m) | ESP32 SFR symbol/bitfield resolver & SDK `*_reg.h` compiler | `wb_sfr('load'\|'compile'\|'resolve'\|'bitfield'\|'query'\|'print_fields', ...)` |
| [wb_reg.m](wb_reg.m) | 32-bit memory-mapped register read, write, dump & masked bitfield RMW | `wb_reg('read'\|'write'\|'dump'\|'bits', port, ...)` |
| [wb_build.m](wb_build.m) | `arduino-cli` compiler, `esptool` uploader & Phase A/B log parser | `wb_build('compile'\|'flash'\|'update'\|'parse_logs', ...)` |

---

## 3. Detailed Module Reference

### 3.1 `init_workbench.m` (Workspace Root)
Initializes the workspace by setting `ESP32_WB_ROOT`, adding `core/` to the MATLAB path, enabling all log levels (`normal`, `warn`, `error`), and returning the `wb_paths()` struct.

### 3.2 `wb_cfg.m` — Configuration Defaults
Returns a plain struct with two sub-structs:
- `toolchain`:
  - `acliBin = 'arduino-cli'` + fallback Windows install paths (`Program Files`, `%LOCALAPPDATA%\Programs`).
  - `fqbn = 'esp32:esp32:esp32:PartitionScheme=min_spiffs'`
  - `partitions = 'min_spiffs'`, `maxAppBytes = 1966080` (~1.96 MB app slot).
  - `sdkRoot = %LOCALAPPDATA%\Arduino15\packages\esp32` (used by `wb_sfr('compile')`).
- `serial`:
  - `defaultBaud = 115200`, `connectTimeoutSec = 2.0`, `bootDrainSec = 0.35`.

### 3.3 `wb_paths.m` — Workspace Directory Map
Resolves workspace directories (`root`, `core`, `firmware`, `lib`, `templates`, `databases`, `build`, `sfrDb`) relative to `ESP32_WB_ROOT` (falling back to the parent folder of `core/`).
- `wb_paths('sketch', path)`: Accepts a relative or absolute `.ino` file or sketch directory and throws `WB:SketchNotFound` if missing.
- `wb_paths('rel', absPath)`: Converts an absolute path to forward-slash workspace-relative form for clean logs.

### 3.4 `wb_log.m` — Structured Plain-Text Logger
Formats every log entry as:
```text
[HH:mm:ss.SSS] [LEVEL ] [MODULE  ] STAGE          | Message
```
- Levels: `normal`, `warn`, `error` (`error` writes to `stderr` fd `2`; others write to `stdout` fd `1`).
- Filter presets: `wb_log('set_level', 'all')`, `'off'`, or any subset (e.g., `wb_log('set_level', 'warn', 'error')` during high-rate telemetry loops).
- Stores the last **1000** formatted lines in a persistent ring buffer accessible via `wb_log('history')` or `esp32_cli('log', 'history')`.

### 3.5 `wb_serial.m` — Multi-Port Serial Transport
Manages multiple simultaneous ESP32 USB connections in a persistent `conns` struct keyed by COM port name:
- `scan`: Lists available ports via `serialportlist("available")`.
- `connect(port, [baud])`: Closes any stale `serialportfind` handles on that port, opens the port with `LF` terminator, drains ESP32 boot noise (`0.35 s`), sends `STATUS`, and **requires** `ESP32_READY` in the response.
- `cmd([port], rawCmd)`: Sends an ASCII line and returns `[resp, latencyMs]`. Protects each port with an explicit `Busy` guard cleared inside `try ... catch` (safe on MATLAB R2026b without `onCleanup` on persistent state). If multiple ports are open, `port` must be passed explicitly (`ESP32:AmbiguousPort`).
- `disconnect([port | 'all'])`: Flushes and deletes the serial handle(s).

### 3.6 `wb_sfr.m` — ESP32 SFR Database & Compiler
Resolves register targets accepted by `wb_reg`:
- Numeric `uint32` addresses (e.g. `0x50001800u32`) or hex strings (`'0x3FF44004'`).
- Exact ESP32 peripheral register names from `databases/esp32_sfr.json` (e.g. `'GPIO_OUT_REG'`), returning `[addr, sym, regMeta]` including bitfield offsets, widths, and access modes (`R`, `W`, `RW`).
- `wb_sfr('compile')`: Parses Espressif's installed SDK `soc.h` and `*_reg.h` headers directly from `cfg.toolchain.sdkRoot` and regenerates `databases/esp32_sfr.json`.
- `wb_sfr('query', pattern)`: Lists matching register names or prints every bitfield of an exact register.

### 3.7 `wb_reg.m` — 32-Bit Memory-Mapped Register Access
Translates high-level MATLAB register operations into ASCII line commands over `wb_serial`:
- `read(port, reg, [n], [showFields])`: Sends `R <HEX32>` once (optionally decoding non-zero SFR bitfields) or `n` consecutive times returning `[vals, timestamps]`.
- `write(port, reg, val)`: Sends `W <HEX32> <HEX32>`, checks the read-back echo, and logs a `MISMATCH` warning if read-back differs.
- `dump(port, reg, n, [showTbl])`: Sends `D <HEX32> <n>` and parses `n` space-separated 32-bit hex words (`1..64`).
- `bits(port, reg, fieldName, [newVal])`: Reads a named SFR bitfield, or performs a masked read-modify-write (`(cur & ~mask) | (newVal << lsb)`).

### 3.8 `wb_build.m` — `arduino-cli` Compile & `esptool` Flash Pipeline
Builds standalone C++ sketches (`.ino` + all sibling `.h`/`.hpp`/`.c`/`.cpp` files in the same folder) using `firmware/lib/` as the shared library search path:
- **Build Cache & Artifact Isolation**:
  - Incremental object cache: `build/_cache/<sketchName>/obj/`
  - Per-build binaries and logs: `build/BLD_<yyyyMMdd_HHmmss>/bin/` and `logs/{compile.log, upload.log}`
- **Phase A (`compile`)**: Invokes `arduino-cli compile -v`, logs resolved libraries (`A1_PREPROC`), compiled vs. cached `.o` counts + `elf2image` + `gen_esp32part` flags (`A2_GCC_LINK`), and Flash/RAM usage (`A3_SIZE`).
- **Phase B (`flash`)**: Verifies the target COM port is not open in `wb_serial`, clears stale handles, invokes `arduino-cli upload -v`, and parses `esptool` output into ROM stub & baud boost (`B1_ROM_STUB`), exact 4-segment flash map `0x1000 bootloader.bin` / `0x8000 partitions.bin` / `0xe000 boot_app0.bin` / `0x10000 sketch.ino.bin` (`B2_FLASH_SEG`), and MD5 verification + RTS hard-reset (`B3_VERIFY_RST`).
- **`update`**: Runs `arduino-cli core update-index` (explicitly noting that `update` refreshes PC package indexes only and never flashes a board).

### 3.9 `esp32_cli.m` — Unified Command Interface
Provides a single ergonomic entry point for both single-board and multi-board sessions:

```matlab
init_workbench;

% Discover & flash
esp32_cli('scan');
esp32_cli('compile', 'firmware/templates/serial_reg_node.ino');
esp32_cli('flash',   'firmware/templates/serial_reg_node.ino', 'COM8');

% Connect & inspect registers
esp32_cli('connect', 'COM8', 115200);
esp32_cli('status');
esp32_cli('sfr', 'GPIO_OUT_REG');
esp32_cli('read', 'GPIO_OUT_REG');
esp32_cli('write', 0x50001800u32, 0x12345678u32);
esp32_cli('dump',  0x50001800u32, 4);

% Multi-board routing with 'on'
esp32_cli('on', 'COM8', 'read', 0x50001804u32);
esp32_cli('on', 'COM9', 'dump', 0x50001804u32, 4);

% Disconnect
esp32_cli('disconnect', 'all');
```

---

## 4. Offline Verification

Run `test_workbench` from the repository root after any edit to `core/`:
1. Verifies `init_workbench` isolates `core/` without leaking experiment UIs onto the MATLAB path.
2. Verifies `wb_sfr` resolves both numeric `uint32` addresses and `GPIO_OUT_REG` (`0x3FF44004`).
3. Scans every `core/*.m` file to assert zero `agv_`, `AGV_`, `board_pins`, or unauthorized `jsondecode` leaks.
4. Verifies `wb_build('parse_logs', ...)` against realistic `arduino-cli` + `esptool v5` output.
5. Verifies `classroom_agv` pin definitions, register bitfield pack/decode, and report error math.
6. Verifies all 3 `digital_twin` virtual room maps (`workshop`, `corridor`, `lab`).
