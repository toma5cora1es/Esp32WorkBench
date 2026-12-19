# Esp32_Workbench

MATLAB and ESP32-WROOM-32 tooling for compiling and flashing Arduino sketches via `arduino-cli` and reading/writing 32-bit memory-mapped registers over USB serial and ESP-NOW.

The generic workbench tooling (`core/`, `firmware/`) is kept separate from board- or project-specific code under `experiments/`.

## Repository Layout

```text
Esp32_Workbench/
├── initialize_workbench.m       # Adds core/ to the MATLAB path and configures logging
├── core/                        # Generic MATLAB modules (command_line, builder, serial_link, registers, ...)
│   └── README.md
├── firmware/                    # Reusable ESP32 C++ transport headers and starter sketches
│   ├── README.md
│   ├── libraries/               # serial_register, esp_now_link
│   └── templates/               # blink.ino, serial_register_node.ino
└── experiments/                 # Self-contained hardware setups built on top of core/
    └── classroom_vehicle/       # Green-AGV Rev 5.2a 2D room mapper (ESP-NOW + USB Master)
```

## Prerequisites

- MATLAB with `serialport` support (no MathWorks Arduino Support Package needed on this branch).
- `arduino-cli` on `PATH` (or installed under `C:\Program Files\Arduino CLI\`) with the Espressif `esp32:esp32` Core 3.x package.

## Quick Start

Initialize the workbench, scan serial ports, and flash/control the Green-AGV:

```matlab
initialize_workbench;

command_line('scan');
command_line('flash', 'experiments/classroom_vehicle/firmware/master_bridge.ino', 'COM8');
command_line('flash', 'experiments/classroom_vehicle/firmware/robot_node.ino',    'COM16');

addpath('experiments/classroom_vehicle/interface');
vehicle_bench_test('all', 'COM8');
room_mapper('COM8');
```

## Register Protocol

Nodes using `serial_register.h` expose a unified line-oriented 32-bit ASCII protocol (`\n` terminated):

| Command | Action on ESP32 | Response |
|---|---|---|
| `STATUS` | Handshake and node tag | `ESP32_READY <tag>` |
| `R <HEX32>` | 32-bit volatile read | `<8-char HEX>` |
| `W <HEX32> <HEX32>...` | Atomic 32-bit volatile write (1..16 words) + read-back | `<HEX0> [HEX1 ...]` |
| `D <HEX32> <N>` | Read `N` consecutive 32-bit words (`1..64`) | `<HEX0> <HEX1> ...` |

## Documentation

- [core/README.md](core/README.md) — MATLAB modules (`command_line`, `builder`, `configuration`, `logger`, `paths`, `registers`, `serial_link`).
- [firmware/README.md](firmware/README.md) — Header-only C++ libraries (`serial_register`, `esp_now_link`) and starter sketches.
- [experiments/classroom_vehicle/README.md](experiments/classroom_vehicle/README.md) — Green-AGV Rev 5.2a firmware, pinout, jumpers, mailbox map, and MATLAB UI.
