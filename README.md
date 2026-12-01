# Esp32_Workbench

MATLAB and ESP32-WROOM-32 tooling for compiling and flashing Arduino sketches via `arduino-cli`, inspecting ESP32 Special Function Registers (SFRs), and reading/writing 32-bit memory-mapped registers over USB serial or TCP.

The workbench tooling (`core/`, `firmware/`, `databases/`) is kept separate from board- or project-specific code. Individual hardware setups live under `experiments/` and add their own paths only when run.

## Repository Layout

```text
Esp32_Workbench/
├── init_workbench.m             # Adds core/ to the MATLAB path and configures logging
├── test_workbench.m             # Offline test suite (core boundaries, build parser, experiment helpers)
├── core/                        # Generic MATLAB modules (serial, register I/O, SFR lookup, build/flash)
│   └── README.md
├── databases/
│   └── esp32_sfr.json           # ESP32-D0WD-V3 peripheral register and bitfield table
├── firmware/                    # Reusable ESP32 C++ transport headers and starter sketches
│   ├── README.md
│   ├── lib/                     # wb_serial_reg, wb_espnow_link, wb_wifi_reg
│   └── templates/               # blank.ino, serial_reg_node.ino
└── experiments/                 # Self-contained hardware setups built on top of core/
    ├── classroom_agv/           # Green-AGV Rev 5.2a 2D room mapper (CUAS Starting Project WS2026)
    └── digital_twin/            # Two-ESP32 hardware-in-the-loop simulator (DUT + SIM)
```

## Prerequisites

- MATLAB with `serialport` and `tcpclient` support (no MathWorks Arduino Support Package needed).
- `arduino-cli` on `PATH` (or installed under `C:\Program Files\Arduino CLI\`) with the Espressif `esp32:esp32` Core 3.x package.

## Quick Start

Initialize the workbench and run the offline checks:

```matlab
init_workbench;
test_workbench;
```

Flash the minimal serial register node and inspect registers from MATLAB:

```matlab
esp32_cli('scan');
esp32_cli('flash', 'firmware/templates/serial_reg_node.ino', 'COM8');
esp32_cli('connect', 'COM8', 115200);

esp32_cli('status');
esp32_cli('sfr', 'GPIO_OUT_REG');
esp32_cli('read', 'GPIO_OUT_REG');
esp32_cli('write', 0x50001800u32, 0x12345678u32);
esp32_cli('dump',  0x50001800u32, 4);

esp32_cli('disconnect', 'all');
```

## Register Protocol

Nodes using `wb_serial_reg.h` (USB UART) or `wb_wifi_reg.h` (SoftAP TCP) expose the same line-oriented ASCII protocol (`\n` terminated):

| Command | Action on ESP32 | Response |
|---|---|---|
| `STATUS` | Handshake and node tag | `ESP32_READY <tag> [IP=...]` |
| `R <HEX32>` | 32-bit volatile read | `<8-char HEX>` |
| `W <HEX32> <HEX32>` | 32-bit volatile write + read-back | `<8-char HEX>` |
| `D <HEX32> <N>` | Read `N` consecutive 32-bit words (`1..64`) | `<HEX0> <HEX1> ...` |

## Documentation

- [core/README.md](core/README.md) — MATLAB modules (`esp32_cli`, `wb_build`, `wb_cfg`, `wb_log`, `wb_paths`, `wb_reg`, `wb_serial`, `wb_sfr`).
- [firmware/README.md](firmware/README.md) — Header-only C++ libraries (`wb_serial_reg`, `wb_espnow_link`, `wb_wifi_reg`) and starter sketches.
- [experiments/classroom_agv/README.md](experiments/classroom_agv/README.md) — Green-AGV Rev 5.2a firmware, pinout, jumpers, register map, and MATLAB UI.
- [experiments/digital_twin/README.md](experiments/digital_twin/README.md) — Two-board DUT/SIM hardware-in-the-loop setup.
