# Green-AGV 2D Room Mapper (`classroom_agv`)

Self-contained experiment for the CUAS Green-AGV Rev 5.2a wireless 2D Room Mapper.
All ESP32 hardware pinouts and safety constants live in C++ ([firmware/agv_pins.h](firmware/agv_pins.h)); the MATLAB UI ([ui/](ui/)) is completely isolated and talks only over memory-mapped registers.

## 1. Folder Layout
- `firmware/agv_pins.h` — Rev 5.2a GPIO pinout, PWM calibration, watchdog & kinematics `#define`s.
- `firmware/agv_core.h` — Shared 6-state safety FSM, ISR encoders, non-blocking HC-SR04, midpoint odometry, LEDs & buzzer.
- `firmware/agv_robot_node.ino` — On-board AGV Slave (ESP-NOW + Serial).
- `firmware/agv_master_bridge.ino` — PC USB-C Master Bridge (`460800` baud Serial <-> ESP-NOW).
- `firmware/agv_usb_master.ino` / `agv_wifi_master.ino` — Single-board USB / Wi-Fi AP fallbacks.
- `ui/agv_bus.m` — Register addresses (`0x50001800`..`0x5000181C`), bitfield codec, Serial/Wi-Fi bus.
- `ui/agv_bench_test.m` — Assert-backed pre-flight hardware checks.
- `ui/agv_mapper.m` & `ui/agv_report.m` — Live 2D occupancy/wall mapper and `.mat`/`.csv` summary exporter.

## 2. Hardware Pinout & Mandatory Jumper Settings (Rev 5.2a)

| Subsystem | ESP32 GPIO | Jumper Setting | Notes |
|---|---|---|---|
| **Motor Left** | `D4` (fwd), `D2` (rev) | Direct (`TC78H611`) | Requires 18650 switch **ON** (~9 V `+VMOT`) |
| **Motor Right** | `D12` (fwd), `D13` (rev) | Direct (`TC78H611`) | Mirror-mounted TT gearmotor |
| **Encoders L / R** | `D19` (L), `D18` (R) | Direct (`74HC14D`) | 20 slots/rev = **40 edges/rev** (`CHANGE` ISR) |
| **HC-SR04 Sonar** | `D27` (TRIG), `D26` (ECHO) | Sensorboard `JP2=1-2`, `JP1=1-2` | Check Sensorboard `L1-3V3` LED ON |
| **Buzzer** | `D32` (PWM) | Main `JP3=2-3` + Sens `JP5=1-2` | Set `AGV_BUZZER_EN 0` in `agv_pins.h` if using `SENS_M` |
| **Front White LEDs** | `D25` (FL), `D33` (FR) | Direct | ON in `MANUAL_DRIVE`, blink in `SCAN` |
| **Rear Red LEDs** | `D14` (RR), `D23` (RL) | Mainboard `JP4=1-2` | Solid in `OBSTACLE_STOP`, 4 Hz blink in `WATCHDOG_FAULT` |
| **Buttons T1 / T2** | `D5` (T1), `D15` (T2) | Mainboard `JP5=1-2` | `T1` = clear fault, `T2` = hardware E-Stop |

## 3. Register Map & Deterministic 6-State FSM
- `0x50001800` (`CMD`): `[31:28] magic` (`0xF` = zero pose/clear) | `[27:24] mode` | `[23:16] aux` (`b0` Front LED, `b1` Rear LED, `b2` Buzzer) | `[15:8] int8 cmdL` | `[7:0] int8 cmdR`.
- `0x50001804` (`TELEM[0..3]`): `[encL:16 | encR:16]`, `[us_mm:16 | mask:8 | fsm:8]`, `[x_mm:16 | y_mm:16]`, `[theta_mrad:16 | vel_mms:16]`.
- `0x50001814` (`RTT_US`), `0x50001818` (`AGE_MS`), `0x5000181C` (`STATS`).
- **FSM States**: `0 INIT` -> `1 IDLE_SAFE` (boot default, `PWM=0`) <-> `2 MANUAL_DRIVE` <-> `3 SCAN`, `4 OBSTACLE_STOP` (`d < 500 mm`), `5 WATCHDOG_FAULT` (`<= 370 ms` cutoff; `SPACE` / `IDLE_SAFE` clears).

## 4. Quick Start (MATLAB)
```matlab
init_workbench;                                  % loads generic core/ ONLY

% 1. Flash standalone C++ sketches (no board config argument needed)
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_master_bridge.ino', 'COM8');
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_robot_node.ino',    'COM16');

% 2. Run isolated AGV bench checks & live 2D mapper
addpath('experiments/classroom_agv/ui');
agv_bench_test('all', 'COM8');                   % lift wheels off floor, battery ON, object <2m ahead
agv_mapper('COM8');                              % WASD=drive, C=scan, SPACE=idle/clear, E=save MAT/CSV
```
