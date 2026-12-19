# Workbench Core (`core/`)

MATLAB modules for USB serial communication, 32-bit memory-mapped register access, logging, and `arduino-cli` compilation/flashing. Nothing in `core/` depends on specific boards, sensors, or experiments; `initialize_workbench.m` adds only this folder to the MATLAB path.

## Modules

| File | Role | Entry Points |
|---|---|---|
| [command_line.m](command_line.m) | Top-level command dispatcher | `scan`, `connect`, `disconnect`, `status`, `compile`, `flash`, `update`, `read`, `write`, `dump`, `command`, `log`, `on` |
| [configuration.m](configuration.m) | Toolchain and serial defaults | `configuration()` |
| [paths.m](paths.m) | Workspace directory and sketch path resolution | `paths()`, `paths('sketch'\|'resolve'\|'relative', p)` |
| [logger.m](logger.m) | 3-level plain-text logger with 1000-line history | `logger('normal'\|'warning'\|'error', mod, stage, msg)`, `set_level`, `get_level`, `history` |
| [serial_link.m](serial_link.m) | Multi-port ASCII serial manager | `serial_link('scan'\|'state'\|'connect'\|'disconnect'\|'command', ...)` |
| [registers.m](registers.m) | 32-bit register read, write, and burst dump | `registers('read'\|'write'\|'dump', port, ...)` |
| [builder.m](builder.m) | `arduino-cli` compile, `esptool` upload, and log parser | `builder('compile'\|'flash'\|'update'\|'parse_logs', ...)` |

## Quick Usage

```matlab
initialize_workbench;

command_line('scan');
command_line('compile', 'firmware/templates/serial_register_node.ino');
command_line('flash',   'firmware/templates/serial_register_node.ino', 'COM8');

command_line('connect', 'COM8', 115200);
command_line('status');
command_line('write', 0x50001800u32, 0x12345678u32);
command_line('read',  0x50001800u32);
command_line('dump',  0x50001800u32, 4);

% Target a specific port when multiple boards are connected
command_line('on', 'COM8', 'read', 0x50001804u32);

command_line('disconnect', 'all');
```
