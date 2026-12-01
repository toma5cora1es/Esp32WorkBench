# Workbench Core (`core/`)

MATLAB modules for serial communication, 32-bit register access, ESP32 SFR lookup, logging, and `arduino-cli` compilation/flashing. Nothing in `core/` depends on specific boards, sensors, or experiments; `init_workbench.m` adds only this folder to the MATLAB path.

## Modules

| File | Role | Entry Points |
|---|---|---|
| [esp32_cli.m](esp32_cli.m) | Top-level command wrapper over the modules below | `scan`, `connect`, `disconnect`, `status`, `compile`, `flash`, `update`, `sfr`, `read`, `write`, `dump`, `bits`, `cmd`, `log`, `on` |
| [wb_cfg.m](wb_cfg.m) | Toolchain and serial defaults | `wb_cfg()` |
| [wb_paths.m](wb_paths.m) | Workspace directory and sketch path resolution | `wb_paths()`, `wb_paths('sketch'\|'resolve'\|'rel', p)` |
| [wb_log.m](wb_log.m) | 3-level plain-text logger with 1000-line history | `wb_log('normal'\|'warn'\|'error', mod, stage, msg)`, `set_level`, `get_level`, `history` |
| [wb_serial.m](wb_serial.m) | Multi-port ASCII serial manager | `wb_serial('scan'\|'state'\|'connect'\|'disconnect'\|'cmd', ...)` |
| [wb_sfr.m](wb_sfr.m) | ESP32 SFR symbol/bitfield resolver and SDK header parser | `wb_sfr('load'\|'compile'\|'resolve'\|'bitfield'\|'query'\|'print_fields', ...)` |
| [wb_reg.m](wb_reg.m) | Register read, write, burst dump, and bitfield RMW | `wb_reg('read'\|'write'\|'dump'\|'bits', port, ...)` |
| [wb_build.m](wb_build.m) | `arduino-cli` compile, `esptool` upload, and log parser | `wb_build('compile'\|'flash'\|'update'\|'parse_logs', ...)` |

## Module Details

### `init_workbench.m` (repository root)
Sets `ESP32_WB_ROOT`, adds `core/` to the MATLAB path, enables all log levels (`normal`, `warn`, `error`), and returns the struct from `wb_paths()`.

### `wb_cfg.m`
Returns toolchain and serial defaults as a plain MATLAB struct (no external config file):
- `toolchain.acliBin = 'arduino-cli'` with fallback paths under `C:\Program Files\Arduino CLI\` and `%LOCALAPPDATA%\Programs\Arduino CLI\`.
- `toolchain.fqbn = 'esp32:esp32:esp32:PartitionScheme=min_spiffs'`, `maxAppBytes = 1966080`.
- `toolchain.sdkRoot = %LOCALAPPDATA%\Arduino15\packages\esp32` (used by `wb_sfr('compile')`).
- `serial.defaultBaud = 115200`, `connectTimeoutSec = 2.0`, `bootDrainSec = 0.35`.

### `wb_paths.m`
Resolves workspace directories (`root`, `core`, `firmware`, `lib`, `templates`, `databases`, `build`, `sfrDb`) relative to `ESP32_WB_ROOT` (or the parent folder of `core/`).
- `wb_paths('sketch', path)` accepts a relative or absolute `.ino` file or sketch folder and throws `WB:SketchNotFound` if missing.
- `wb_paths('rel', absPath)` converts an absolute path to a forward-slash path relative to the repo root.

### `wb_log.m`
Formats messages as:

```text
[HH:mm:ss.SSS] [LEVEL ] [MODULE  ] STAGE          | Message
```

- Levels: `normal`, `warn`, `error` (`error` writes to stderr; `normal` and `warn` write to stdout).
- Filter with `wb_log('set_level', 'all')`, `'off'`, or a subset such as `wb_log('set_level', 'warn', 'error')`.
- Keeps the last 1000 lines in a ring buffer (`wb_log('history')` or `esp32_cli('log', 'history')`).

### `wb_serial.m`
Tracks open USB serial ports in a persistent struct keyed by COM port name:
- `scan` returns `serialportlist("available")`.
- `connect(port, [baud])` closes stale `serialportfind` handles on that port, opens it with `LF` terminator, waits `0.35 s` to drain boot output, sends `STATUS`, and requires `ESP32_READY` in the reply.
- `cmd([port], rawCmd)` sends a line and returns `[resp, latencyMs]`. A per-port `Busy` flag is cleared in `try ... catch` (avoiding `onCleanup` on persistent state). When multiple ports are open, `port` must be passed explicitly (`ESP32:AmbiguousPort`).
- `disconnect([port | 'all'])` flushes and closes the serial handle(s).

### `wb_sfr.m`
Resolves register targets passed to `wb_reg`:
- Numeric `uint32` addresses (`0x50001800u32`) or hex strings (`'0x3FF44004'`).
- Register names from `databases/esp32_sfr.json` (e.g. `'GPIO_OUT_REG'`), returning `[addr, sym, regMeta]` with bitfield offsets, widths, and access modes.
- `wb_sfr('compile')` parses `soc.h` and `*_reg.h` from the installed Espressif SDK (`cfg.toolchain.sdkRoot`) to regenerate `databases/esp32_sfr.json`.
- `wb_sfr('query', pattern)` searches register names or prints all bitfields for an exact match.

### `wb_reg.m`
Maps MATLAB calls to the ASCII register commands over `wb_serial`:
- `read(port, reg, [n], [showFields])`: sends `R <HEX32>` once (optionally decoding non-zero SFR bitfields) or `n` times returning `[vals, timestamps]`.
- `write(port, reg, val)`: sends `W <HEX32> <HEX32>` and logs a `MISMATCH` warning if the read-back differs.
- `dump(port, reg, n, [showTbl])`: sends `D <HEX32> <n>` (`1..64`) and parses the returned hex words.
- `bits(port, reg, fieldName, [newVal])`: reads a named bitfield or performs a masked read-modify-write.

### `wb_build.m`
Compiles and flashes sketches (`.ino` plus sibling `.h`/`.hpp`/`.c`/`.cpp` files) with `--libraries firmware/lib`:
- Incremental `.o` cache is stored in `build/_cache/<sketchName>/obj/`.
- Build outputs and verbose logs go to `build/BLD_<yyyyMMdd_HHmmss>/bin/` and `logs/{compile.log, upload.log}`.
- `compile` runs `arduino-cli compile -v` and parses resolved libraries, compiled vs. cached object counts, `elf2image` / `gen_esp32part`, and flash/RAM usage.
- `flash` checks that the port is not held by `wb_serial`, runs `arduino-cli upload -v`, and parses `esptool` output (ROM stub, baud change, flash segments at `0x1000` / `0x8000` / `0xe000` / `0x10000`, hash verification, and RTS reset).
- `update` runs `arduino-cli core update-index` (updates local package indexes only; does not touch any board).

### `esp32_cli.m`
Command dispatcher for single-board and multi-board sessions:

```matlab
init_workbench;

esp32_cli('scan');
esp32_cli('compile', 'firmware/templates/serial_reg_node.ino');
esp32_cli('flash',   'firmware/templates/serial_reg_node.ino', 'COM8');

esp32_cli('connect', 'COM8', 115200);
esp32_cli('status');
esp32_cli('sfr', 'GPIO_OUT_REG');
esp32_cli('read', 'GPIO_OUT_REG');
esp32_cli('write', 0x50001800u32, 0x12345678u32);
esp32_cli('dump',  0x50001800u32, 4);

% Target a specific port when multiple boards are connected
esp32_cli('on', 'COM8', 'read', 0x50001804u32);
esp32_cli('on', 'COM9', 'dump', 0x50001804u32, 4);

esp32_cli('disconnect', 'all');
```

## Offline Checks

Run `test_workbench` from the repository root after changing files in `core/`. For `core/`, it checks path isolation, `wb_sfr` resolution (`uint32` and `GPIO_OUT_REG`), absence of experiment or unauthorized `jsondecode` references inside `core/*.m`, and `wb_build('parse_logs', ...)` output parsing.
