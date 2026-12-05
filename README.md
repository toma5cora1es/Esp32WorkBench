# Esp32_Workbench

MATLAB and ESP32-WROOM-32 tooling for compiling and flashing Arduino sketches via `arduino-cli`, inspecting ESP32 Special Function Registers (SFRs), and reading/writing 32-bit memory-mapped registers over USB serial or TCP.

The workbench tooling (`core/`, `firmware/`, `databases/`) is kept separate from board- or project-specific code. Individual hardware setups live under `experiments/` and add their own paths only when run.

## Repository Layout

```text
Esp32_Workbench/
├── initialize_workbench.m       # Adds core/ to the MATLAB path and configures logging
├── test_workbench.m             # Offline test suite (core boundaries, build parser, experiment helpers)
├── core/                        # Generic MATLAB modules (serial_link, registers, register_map, builder, ...)
│   └── README.md
├── databases/
│   └── esp32_registers.json     # ESP32-D0WD-V3 peripheral register and bitfield table
├── firmware/                    # Reusable ESP32 C++ transport headers and starter sketches
│   ├── README.md
│   ├── libraries/               # serial_register, esp_now_link, wifi_register
│   └── templates/               # blink.ino, serial_register_node.ino
└── experiments/                 # Self-contained hardware setups built on top of core/
    ├── classroom_vehicle/       # Green-AGV Rev 5.2a 2D room mapper (CUAS Starting Project WS2026)
    └── digital_twin/            # Two-ESP32 hardware-in-the-loop simulator (Device + Simulator)
```

## Prerequisites

- MATLAB with `serialport` and `tcpclient` support (no MathWorks Arduino Support Package needed).
- `arduino-cli` on `PATH` (or installed under `C:\Program Files\Arduino CLI\`) with the Espressif `esp32:esp32` Core 3.x package.

## Quick Start

Initialize the workbench and run the offline checks:

```matlab
initialize_workbench;
test_workbench;
```

Flash the minimal serial register node and inspect registers from MATLAB:

```matlab
command_line('scan');
command_line('flash', 'firmware/templates/serial_register_node.ino', 'COM8');
command_line('connect', 'COM8', 115200);

command_line('status');
command_line('registers', 'GPIO_OUT_REG');
command_line('read', 'GPIO_OUT_REG');
command_line('write', 0x50001800u32, 0x12345678u32);
command_line('dump',  0x50001800u32, 4);

command_line('disconnect', 'all');
```

## Register Protocol

Nodes using `serial_register.h` (USB UART) or `wifi_register.h` (SoftAP TCP) expose the same line-oriented ASCII protocol (`\n` terminated):

| Command | Action on ESP32 | Response |
|---|---|---|
| `STATUS` | Handshake and node tag | `ESP32_READY <tag> [IP=...]` |
| `R <HEX32>` | 32-bit volatile read | `<8-char HEX>` |
| `W <HEX32> <HEX32>` | 32-bit volatile write + read-back | `<8-char HEX>` |
| `D <HEX32> <N>` | Read `N` consecutive 32-bit words (`1..64`) | `<HEX0> <HEX1> ...` |

## Documentation

- [core/README.md](core/README.md) — MATLAB modules (`command_line`, `builder`, `configuration`, `logger`, `paths`, `registers`, `serial_link`, `register_map`).
- [firmware/README.md](firmware/README.md) — Header-only C++ libraries (`serial_register`, `esp_now_link`, `wifi_register`) and starter sketches.
- [experiments/classroom_vehicle/README.md](experiments/classroom_vehicle/README.md) — Green-AGV Rev 5.2a firmware, pinout, jumpers, register map, and MATLAB UI.
- [experiments/digital_twin/README.md](experiments/digital_twin/README.md) — Two-board Device/Simulator hardware-in-the-loop setup.
