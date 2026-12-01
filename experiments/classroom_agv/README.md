# Green-AGV 2D Room Mapper (`classroom_agv`)

Experiment for the Carinthia University of Applied Sciences (CUAS) Green-AGV Rev 5.2a robot (*Starting Project WS2026*).

Hardware pin definitions, PWM limits, watchdogs, and wheel kinematics live in [firmware/agv_pins.h](firmware/agv_pins.h). The MATLAB side under [ui/](ui/) communicates with the robot solely through the RTC slow-memory register block (`0x50001800`..`0x5000181C`).

## Folder Contents

- `firmware/agv_pins.h` — Rev 5.2a GPIOs, PWM settings, watchdog thresholds, and kinematics constants.
- `firmware/agv_core.h` — 6-state FSM, encoder/ultrasonic ISRs, midpoint odometry, LEDs, and buzzer control.
- `firmware/agv_master_bridge.ino` — PC USB-C bridge (`460800` baud serial <-> ESP-NOW channel 6, `120 ms` host watchdog).
- `firmware/agv_robot_node.ino` — On-board AGV node (ESP-NOW + serial, `250 ms` link watchdog).
- `firmware/agv_wifi_master.ino` — Single-board Wi-Fi SoftAP TCP (`:3333`) alternative.
- `firmware/agv_usb_master.ino` — Single-board tethered USB alternative.
- `ui/agv_bus.m` — Register addresses, bitfield pack/decode helpers, and Serial/Wi-Fi adapter.
- `ui/agv_mapper.m` — 2D log-odds occupancy grid UI (`150 x 150 cm` arena, `5 cm` cells).
- `ui/agv_report.m` — Pose error and latency statistics, `.mat`/`.csv` export, and summary plot.
- `ui/agv_bench_test.m` — Hardware bench tests (`link`, `leds_buzzer`, `watchdog`, `ultrasonic`, `sonar_live`, `motors`, `straight`, `deadband`).
- `ui/agv_wifi_join.m` / `ui/wifi_reg_io.m` — Windows `netsh` helper and TCP line transport for `agv_wifi_master.ino`.

## Hardware Pinout & Jumpers (Rev 5.2a)

| Subsystem | ESP32 GPIO | Jumper Setting | Notes |
|---|---|---|---|
| Motor Left (`TC78H611`) | `D4` (fwd), `D2` (rev) | Direct | 2 kHz, 10-bit LEDC PWM; 18650 battery switch ON (~9 V `+VMOT`) |
| Motor Right (`TC78H611`) | `D12` (fwd), `D13` (rev) | Direct | Mirror-mounted TT gearmotor; `D12` must stay LOW at boot |
| Encoders L / R (`ITR9608`) | `D19` (L), `D18` (R) | Direct (`74HC14D`) | 20 slots/rev = 40 edges/rev (`CHANGE` ISR); sign inferred from PWM |
| HC-SR04 Ultrasonic | `D26` (TRIG), `D27` (ECHO) | Sensorboard `JP2=1-2`, `JP1=1-2` | Non-blocking echo ISR, 60 ms poll, 3-sample median; check `L1-3V3` LED |
| Buzzer (`D32`) | `D32` (PWM 40% duty) | Main `JP3=2-3` + Sens `JP5=1-2` | Set `AGV_BUZZER_EN 0` in `agv_pins.h` to use `D32` for `SENS_M` |
| Front White LEDs | `D25` (FL), `D33` (FR) | Direct | Solid in `MANUAL_DRIVE`; slow/fast blink in `SCAN` |
| Rear Red LEDs | `D14` (RR), `D23` (RL) | Mainboard `JP4=1-2` | Solid in `OBSTACLE_STOP` and reverse; 4 Hz blink in `WATCHDOG_FAULT` |
| Push-Buttons T1 / T2 | `D5` (T1), `D15` (T2) | Mainboard `JP5=1-2` | `T1` clears watchdog fault; `T2` triggers hardware E-Stop (`IDLE_SAFE`) |
| Floor Reflective L / R | `D34` (L), `D35` (R) | Mainboard `JP1=1-2`, `JP2=1-2` | Input-only GPIOs (no internal pull-up/down); threshold on trimmer `R13` |

## Register Map & State Machine

- `0x50001800` (`CMD`): `[31:28] magic` (`0xF` resets encoders, pose, and latched faults) | `[27:24] mode` | `[23:16] aux` (`b0` Front LED, `b1` Rear LED, `b2` Buzzer) | `[15:8] int8 cmdL` (`-100..100`) | `[7:0] int8 cmdR` (`-100..100`).
- `0x50001804` (`TELEM[0]`): `[31:16] int16 encL` | `[15:0] int16 encR`.
- `0x50001808` (`TELEM[1]`): `[31:16] uint16 us_mm` | `[15:8] mask` (`b0=lineR, b1=lineM, b2=lineL, b3=T1, b4=T2, b5=buzzerOn`) | `[7:0] uint8 fsm`.
- `0x5000180C` (`TELEM[2]`): `[31:16] int16 x_mm` | `[15:0] int16 y_mm`.
- `0x50001810` (`TELEM[3]`): `[31:16] int16 theta_mrad` | `[15:0] int16 vel_mms`.
- `0x50001814` (`RTT_US`), `0x50001818` (`AGE_MS`), `0x5000181C` (`STATS`).

FSM states:
- `0 INIT` -> `1 IDLE_SAFE` (boot default, `PWM=0`)
- `2 MANUAL_DRIVE` (manual driving; forward blocked if obstacle < `500 mm`)
- `3 SCAN` (in-place rotation scan)
- `4 OBSTACLE_STOP` (latched below `500 mm`, clears at `>= 530 mm`)
- `5 WATCHDOG_FAULT` (triggered if armed link goes silent past `250 ms` on slave / `120 ms` on bridge; cleared by `IDLE_SAFE`, `SPACE`, or button `T1`)

## Usage (MATLAB)

### Dual-board ESP-NOW stack (primary)

```matlab
init_workbench;

esp32_cli('scan');
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_master_bridge.ino', 'COM8');
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_robot_node.ino',    'COM16');

addpath('experiments/classroom_agv/ui');
agv_bench_test('all', 'COM8');   % Lift wheels off floor, 18650 switch ON, target 60-120 cm ahead
agv_mapper('COM8');              % WASD/Arrows=Drive | C=Scan | Space=IDLE/Clear | R=Reset | E=Save
```

### Single-board alternatives

- Wi-Fi SoftAP: flash `agv_wifi_master.ino` and run `agv_mapper('wifi')` (connects to `GreenAGV_AP` at `192.168.4.1:3333`).
- Tethered USB: flash `agv_usb_master.ino` and run `agv_mapper('COM16')`.

### Individual bench tests

```matlab
agv_bench_test('link', 'COM8');
agv_bench_test('leds_buzzer', 'COM8');
agv_bench_test('watchdog', 'COM8');
agv_bench_test('ultrasonic', 'COM8');
agv_bench_test('sonar_live', 'COM8');
agv_bench_test('motors', 'COM8');
agv_bench_test('straight', 'COM8');
agv_bench_test('deadband', 'COM8');
```
