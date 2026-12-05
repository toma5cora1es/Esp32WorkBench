# Esp32_Workbench

Cross-platform (Windows & Linux) MATLAB hardware workbench for compiling and flashing Arduino sketches via `arduino-cli`, inspecting microcontroller Special Function Registers (SFRs), and reading/writing memory-mapped registers over USB serial or TCP across multiple development boards.

The workbench tooling (`core/`, `firmware/`, `databases/`) is kept separate from board- or project-specific code. Individual hardware setups live under `experiments/` and add their own paths only when run.

## Supported Boards

| Target ID (`configuration('set', ...)`) | Board & MCU | Architecture | Register Width / Stride | Database (`databases/`) | Uploader |
|---|---|---|---|---|---|
| `esp32` *(default)* | ESP32-WROOM-32 (`ESP32-D0WD-V3`) | `esp32` | 32-bit / 4 B | `esp32_registers.json` | `esptool` |
| `arduino_nano` | Arduino Nano (`ATmega328P`, new bootloader) | `avr` | 8-bit / 1 B | `atmega328p_registers.json` | `avrdude` |
| `arduino_nano_old_bootloader` | Arduino Nano (`ATmega328P`, old bootloader) | `avr` | 8-bit / 1 B | `atmega328p_registers.json` | `avrdude` |
| `stm32_nucleo_f446re` | STMicroelectronics Nucleo-F446RE (`STM32F446RE`) | `stm32` | 32-bit / 4 B | `stm32f446re_registers.json` | `mass_storage` (`NOD_F446RE`) |

## Repository Layout

```text
Esp32_Workbench/
├── initialize_workbench.m            # Adds core/ to the MATLAB path and configures logging
├── test_workbench.m                  # 10 offline multi-board & boundary assertions
├── core/                             # Generic MATLAB modules (serial_link, registers, register_map, builder, ...)
│   └── README.md
├── databases/
│   ├── esp32_registers.json          # ESP32-D0WD-V3 peripheral register & bitfield table
│   ├── atmega328p_registers.json     # ATmega328P AVR SFR & bitfield table
│   └── stm32f446re_registers.json    # STM32F446RE CMSIS peripheral register & bitfield table
├── firmware/                         # Reusable C++ transport headers and starter sketches
│   ├── README.md
│   ├── libraries/                    # serial_register (all arches), esp_now_link & wifi_register (ESP32)
│   └── templates/                    # blink.ino, serial_register_node.ino
└── experiments/                      # Self-contained hardware setups built on top of core/
    ├── classroom_vehicle/            # Green-AGV Rev 5.2a 2D room mapper (CUAS Starting Project WS2026)
    └── digital_twin/                 # Two-board hardware-in-the-loop simulator (ESP32, Nano, Nucleo-F446RE)
```

## Prerequisites

### Windows & Linux (Common)
- MATLAB (R2022b+ / R2026b tested) with built-in `serialport` and `tcpclient` (no MathWorks Arduino Support Package required).
- `arduino-cli` on `PATH` (or `~/bin`, `/usr/local/bin`, `~/.local/bin` on Linux; `C:\Program Files\Arduino CLI\` on Windows) with the cores you need installed:
  - `esp32:esp32` (Core 3.x)
  - `arduino:avr`
  - `STMicroelectronics:stm32`

### Linux Setup Notes
- Add your user to the serial group and re-login so `/dev/ttyUSB*` and `/dev/ttyACM*` are writable:
  ```bash
  sudo usermod -aG dialout "$USER"
  ```
- For **Nucleo-F446RE** MassStorage flashing on Linux, ensure the `NOD_F446RE` ST-LINK drive mounts automatically under `/media/$USER/NOD_F446RE` or `/run/media/$USER/NOD_F446RE` (most desktop file managers mount USB drives automatically, or mount `/dev/disk/by-label/NOD_F446RE`).
- External tool calls from MATLAB automatically clear `LD_LIBRARY_PATH` (`env -u LD_LIBRARY_PATH ...`) so MATLAB's bundled shared libraries do not break `arduino-cli` or `nmcli`.
- For Wi-Fi (`wifi_connection.m`) on Linux, ensure `NetworkManager` (`nmcli`) is active.

## Quick Start

Initialize the workbench and run the offline multi-board checks:

```matlab
initialize_workbench;
test_workbench;
```

Select a board, flash the serial register node, and inspect hardware registers live:

```matlab
command_line('scan');

% Example 1: ESP32 (COM8 on Windows or /dev/ttyUSB0 on Linux)
command_line('board', 'esp32');
command_line('flash', 'firmware/templates/serial_register_node.ino', 'COM8');
command_line('connect', 'COM8', 115200);
command_line('registers', 'GPIO_OUT_REG');
command_line('read', 'GPIO_OUT_REG');

% Example 2: Arduino Nano connected simultaneously on COM7 (or /dev/ttyUSB1)
command_line('board', 'arduino_nano');
command_line('flash', 'firmware/templates/serial_register_node.ino', 'COM7');
command_line('connect', 'COM7', 115200);
command_line('on', 'COM7', 'read', 'PORTB');

% Example 3: STM32 Nucleo-F446RE flashed via NOD_F446RE MassStorage and read on COM17 (or /dev/ttyACM0)
command_line('board', 'stm32_nucleo_f446re');
command_line('flash', 'firmware/templates/serial_register_node.ino', 'auto');
command_line('connect', 'COM17', 115200);
command_line('on', 'COM17', 'bits', 'GPIOA_MODER', 'MODER5', 1); % LD2 (PA5) output without touching PA2/PA3 USART2
command_line('on', 'COM17', 'bits', 'GPIOA_ODR', 'OD5', 1);

command_line('disconnect', 'all');
```

## Register Protocol

Nodes using `serial_register.h` (USB UART) or `wifi_register.h` (SoftAP TCP) expose the same line-oriented ASCII protocol (`\n` terminated):

| Command | Action on Target | Response |
|---|---|---|
| `STATUS` | Handshake, architecture, and node tag | `WORKBENCH_READY <tag> ARCH=<ESP32\|AVR\|STM32> [IP=...]` |
| `R <HEX32>` | Volatile register / virtual mailbox read | `<8-char HEX>` |
| `W <HEX32> <HEX32>` | Volatile write + read-back | `<8-char HEX>` |
| `D <HEX32> <N>` | Read `N` consecutive words (`1..64`) | `<HEX0> <HEX1> ...` |

## Documentation

- [core/README.md](core/README.md) — MATLAB modules (`command_line`, `builder`, `configuration`, `logger`, `paths`, `registers`, `serial_link`, `register_map`).
- [firmware/README.md](firmware/README.md) — Cross-platform & ESP32 C++ libraries (`serial_register`, `esp_now_link`, `wifi_register`) and starter sketches.
- [experiments/classroom_vehicle/README.md](experiments/classroom_vehicle/README.md) — Green-AGV Rev 5.2a firmware, pinout, jumpers, register map, and MATLAB UI.
- [experiments/digital_twin/README.md](experiments/digital_twin/README.md) — Two-board Device/Simulator hardware-in-the-loop setup across ESP32, Arduino Nano, and Nucleo-F446RE.
