# Workbench Core (`core/`)

Generic, cross-platform (Windows & Linux) MATLAB modules for multi-board serial communication, register access across ESP32 / AVR / STM32 architectures, SFR lookup, plain-text logging, and `arduino-cli` compilation/flashing. Nothing in `core/` depends on specific experiments or boards; `initialize_workbench.m` adds only this folder to the MATLAB path.

## Modules

| File | Role | Entry Points |
|---|---|---|
| [command_line.m](command_line.m) | Top-level command dispatcher | `boards`, `board`, `scan`, `connect`, `disconnect`, `status`, `compile`, `flash`, `update`, `registers`, `read`, `write`, `dump`, `bits`, `command`, `log`, `on` |
| [configuration.m](configuration.m) | Board profiles (`esp32`, `arduino_nano`, `arduino_nano_old_bootloader`, `stm32_nucleo_f446re`), OS paths, and port normalizer | `configuration()`, `set`, `get`, `targets`, `profiles`, `for_architecture`, `normalize_port` |
| [paths.m](paths.m) | Workspace directory and target-aware database/sketch paths | `paths()`, `paths('sketch'\|'resolve'\|'relative'\|'register_database', ...)` |
| [logger.m](logger.m) | 3-level plain-text logger with 1000-line history | `logger('normal'\|'warning'\|'error', mod, stage, msg)`, `set_level`, `get_level`, `history` |
| [serial_link.m](serial_link.m) | Multi-port ASCII serial manager (`WORKBENCH_READY` / `ARCH=` parsing) | `serial_link('scan'\|'state'\|'connect'\|'disconnect'\|'command', ...)` |
| [register_map.m](register_map.m) | Per-target SFR symbol/bitfield resolver and ESP32 / STM32 CMSIS header compiler | `register_map('load'\|'compile'\|'resolve'\|'bitfield'\|'query'\|'print_fields', ...)` |
| [registers.m](registers.m) | Per-port architecture-aware read, write, burst dump, and bitfield RMW | `registers('read'\|'write'\|'dump'\|'bits', port, ...)` |
| [builder.m](builder.m) | `arduino-cli` compile & `esptool` / `avrdude` / `MassStorage` (`NOD_F446RE`) / `SWD` upload | `builder('compile'\|'flash'\|'update'\|'parse_logs', ...)` |

## Quick Usage

```matlab
initialize_workbench;

command_line('boards');
command_line('scan');

command_line('board', 'esp32');
command_line('compile', 'firmware/templates/serial_register_node.ino');
command_line('flash',   'firmware/templates/serial_register_node.ino', 'COM8');

command_line('connect', 'COM8', 115200);
command_line('status');
command_line('registers', 'GPIO_OUT_REG');
command_line('read', 'GPIO_OUT_REG');
command_line('write', 0x50001800u32, 0x12345678u32);
command_line('dump',  0x50001800u32, 4);

% Target specific ports simultaneously across different architectures
command_line('on', 'COM8',  'read', 'GPIO_OUT_REG');
command_line('on', 'COM7',  'read', 'PORTB');
command_line('on', 'COM17', 'bits', 'GPIOA_ODR', 'OD5', 1);

command_line('disconnect', 'all');
```
