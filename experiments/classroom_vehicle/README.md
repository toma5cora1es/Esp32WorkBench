# Green-AGV 2D Room Mapper (`classroom_vehicle`)

Experiment for the Carinthia University of Applied Sciences (CUAS) Green-AGV Rev 5.2a robot (*Starting Project WS2026*).

Hardware pin definitions, PWM limits, watchdogs, and wheel kinematics live in [firmware/vehicle_pins.h](firmware/vehicle_pins.h). The MATLAB side under [interface/](interface/) communicates with the robot solely through the RTC slow-memory register block (`0x50001800`..`0x5000181C`).

## Folder Contents

- `firmware/vehicle_pins.h` — Rev 5.2a GPIOs, PWM settings, watchdog thresholds, and kinematics constants.
- `firmware/vehicle_core.h` — 6-state FSM, encoder/ultrasonic ISRs, midpoint odometry, LEDs, and buzzer control.
- `firmware/master_bridge.ino` — PC USB-C bridge (`460800` baud serial <-> ESP-NOW channel 6, `120 ms` host watchdog).
- `firmware/robot_node.ino` — On-board AGV node (ESP-NOW + serial, `250 ms` link watchdog).
- `firmware/wifi_master.ino` — Single-board Wi-Fi SoftAP TCP (`:3333`) alternative.
- `firmware/serial_master.ino` — Single-board tethered USB alternative.
- `interface/vehicle_bus.m` — Register addresses, bitfield pack/decode helpers, and Serial/Wi-Fi adapter.
- `interface/room_mapper.m` — 2D log-odds occupancy grid UI (`150 x 150 cm` arena, `5 cm` cells).
- `interface/run_report.m` — Pose error and latency statistics, `.mat`/`.csv` export, and summary plot.
- `interface/vehicle_bench_test.m` — Hardware bench tests (`link`, `leds_buzzer`, `watchdog`, `ultrasonic`, `sonar_live`, `motors`, `straight`, `deadband`).
- `interface/wifi_connection.m` / `interface/wifi_transport.m` — Cross-platform Wi-Fi helper (Windows `netsh` / Linux `nmcli`) and TCP line transport for `wifi_master.ino`.

## Hardware Pinout & Jumpers (Rev 5.2a)

| Subsystem | ESP32 GPIO | Jumper Setting | Notes |
|---|---|---|---|
| Motor Left (`TC78H611`) | `D4` (fwd), `D2` (rev) | Direct | 2 kHz, 10-bit LEDC PWM; 18650 battery switch ON (~9 V `+VMOT`) |
| Motor Right (`TC78H611`) | `D12` (fwd), `D13` (rev) | Direct | Mirror-mounted TT gearmotor; `D12` must stay LOW at boot |
| Encoders L / R (`ITR9608`) | `D19` (L), `D18` (R) | Direct (`74HC14D`) | 20 slots/rev = 40 edges/rev (`CHANGE` ISR); sign inferred from PWM |
| HC-SR04 Ultrasonic | `D26` (TRIG), `D27` (ECHO) | Sensorboard `JP2=1-2`, `JP1=1-2` | Non-blocking echo ISR, 60 ms poll, 3-sample median |
| Buzzer (`D32`) | `D32` (PWM 40% duty) | Main `JP3=2-3` + Sens `JP5=1-2` | Set `VEHICLE_BUZZER_ENABLED 0` in `vehicle_pins.h` to use `D32` for `SENS_M` |
| Front White LEDs | `D25` (FL), `D33` (FR) | Direct | Solid in `MANUAL_DRIVE`; slow/fast blink in `SCAN` |
| Rear Red LEDs | `D14` (RR), `D23` (RL) | Mainboard `JP4=1-2` | Solid in `OBSTACLE_STOP` and reverse; 4 Hz blink in `WATCHDOG_FAULT` |
| Push-Buttons T1 / T2 | `D5` (T1), `D15` (T2) | Mainboard `JP5=1-2` | `T1` clears watchdog fault; `T2` triggers hardware E-Stop (`IDLE_SAFE`) |
| Floor Reflective L / R | `D34` (L), `D35` (R) | Mainboard `JP1=1-2`, `JP2=1-2` | Input-only GPIOs (no internal pull-up/down) |

## Usage (MATLAB)

```matlab
initialize_workbench;

command_line('scan');
command_line('flash', 'experiments/classroom_vehicle/firmware/master_bridge.ino', 'COM8');
command_line('flash', 'experiments/classroom_vehicle/firmware/robot_node.ino',    'COM16');

addpath('experiments/classroom_vehicle/interface');
vehicle_bench_test('all', 'COM8');
room_mapper('COM8');
```
