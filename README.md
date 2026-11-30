# ESP32 Workbench & CUAS Green-AGV 2D Room Mapper

A clean, modular **MATLAB + ESP32-WROOM-32** hardware-in-the-loop (HIL) workbench and its flagship application: the **Carinthia University of Applied Sciences (CUAS) Green-AGV Rev 5.2a Wireless 2D Room Mapper** (*Starting Project WS2026*).

The repository enforces a strict **zero-coupling boundary**:
- `core/` and `firmware/` provide pure, generic ESP32 tooling (USB serial register transport, 32-bit SFR database, `arduino-cli`/`esptool` build pipeline, and reusable C++ transport headers).
- `experiments/` holds isolated, self-contained applications (`classroom_agv` and `digital_twin`) with their own C++ pin headers and MATLAB UIs.

---

## 1. Repository Architecture

```text
Esp32_Workbench/
├── init_workbench.m                     # Adds ONLY core/ to MATLAB path; configures logging
├── test_workbench.m                     # 6-part offline assert suite (core isolation, build parser, codec, reports, maps)
├── AGENTS.md                            # Cross-model engineering rules and architecture guide for AI agents
├── core/                                # Pure generic ESP32 MATLAB core (ZERO experiment or JSON config coupling)
│   ├── README.md                        # Full API reference for all 8 core modules
│   ├── esp32_cli.m                      # Thin CLI dispatcher (scan, connect, compile, flash, update, sfr, read/write/dump/bits)
│   ├── wb_build.m                       # arduino-cli compile + esptool USB upload + incremental .o cache + Phase A/B log parser
│   ├── wb_cfg.m                         # Plain-MATLAB toolchain & serial configuration (FQBN, min_spiffs, default baud)
│   ├── wb_log.m                         # 3-level plain-text logger (normal | warn | error) with 1000-line history
│   ├── wb_paths.m                       # Workspace directory map and relative/sketch path resolver
│   ├── wb_reg.m                         # 32-bit register read / write / burst dump / masked bitfield RMW over wb_serial
│   ├── wb_serial.m                      # Multi-port fail-fast ASCII line transport with ESP32_READY handshake
│   └── wb_sfr.m                         # ESP32 Special Function Register symbol resolver + SDK header compiler
├── databases/
│   └── esp32_sfr.json                   # Compiled ESP32-D0WD-V3 peripheral register & bitfield database
├── firmware/                            # Reusable, experiment-agnostic ESP32 C++ libraries and starter sketches
│   ├── README.md                        # Protocol specs for Serial, ESP-NOW, and Wi-Fi SoftAP register servers
│   ├── lib/
│   │   ├── wb_serial_reg/wb_serial_reg.h    # ASCII line register server (STATUS / R / W / D) over USB UART
│   │   ├── wb_espnow_link/wb_espnow_link.h  # Core 3.x packed 32-byte ESP-NOW frame link with echo timestamping
│   │   └── wb_wifi_reg/wb_wifi_reg.h        # SoftAP TCP (:3333) ASCII register server (identical STATUS / R / W / D)
│   └── templates/
│       ├── blank.ino                        # Minimal GPIO2 blink template
│       └── serial_reg_node.ino              # Minimal memory-mapped register server node
└── experiments/
    ├── classroom_agv/                   # Green-AGV Rev 5.2a 2D Room Mapper (firmware + MATLAB UI + bench tests)
    │   ├── README.md                    # Pinout, jumper matrix, register map, FSM, and quick start
    │   ├── firmware/
    │   │   ├── agv_pins.h               # Single source of truth: Rev 5.2a GPIOs, PWM, safety cutoffs, kinematics
    │   │   ├── agv_core.h               # 6-state safety FSM, IRAM ISRs (encoders + HC-SR04), midpoint odometry, LEDs/buzzer
    │   │   ├── agv_master_bridge.ino    # Primary PC USB-C bridge (460800 baud Serial <-> ESP-NOW Ch 6, 120 ms host WD)
    │   │   ├── agv_robot_node.ino       # Primary on-board AGV Slave (ESP-NOW + Serial, 250 ms WD, 150 ms fault beacon)
    │   │   ├── agv_wifi_master.ino      # Single-board Wi-Fi SoftAP TCP (:3333) wireless backup
    │   │   └── agv_usb_master.ino       # Single-board tethered USB bench fallback
    │   └── ui/
    │       ├── agv_bus.m                # Register contract (0x50001800..0x5000181C), bitfield pack/decode, Serial/Wi-Fi adapter
    │       ├── agv_mapper.m             # Live 2D log-odds occupancy grid mapper (150x150 cm arena, 5 cm cells)
    │       ├── agv_report.m             # Start-goal error & latency statistics, .mat/.csv export, 3-panel summary plot
    │       ├── agv_bench_test.m         # Assert-backed hardware test suite (link, leds_buzzer, watchdog, sonar, motors, straight, deadband)
    │       ├── agv_wifi_join.m          # Windows netsh helper to join/restore GreenAGV_AP (192.168.4.1)
    │       └── wifi_reg_io.m            # MATLAB TCP line register transport for agv_wifi_master
    └── digital_twin/                    # Two-ESP32 Hardware-in-the-Loop (HIL) Digital Twin
        ├── README.md                    # HIL quick start
        ├── firmware/
        │   ├── twin_pins.h              # Unified Rev 5.2a DUT/SIM pin definitions
        │   ├── agv_dut_node.ino         # Board A (DUT): motor PWM, encoder/echo ISRs, midpoint odometry
        │   └── agv_sim_node.ino         # Board B (SIM): PWM duty/freq capture ISR, microsecond echo & encoder synthesis
        └── ui/
            ├── run_wire_audit.m         # 5-subsystem physical jumper verification between DUT and SIM
            ├── twin_explorer.m          # Live raycast HIL simulator & occupancy mapper
            └── twin_maps.m              # Plain-MATLAB virtual arenas (workshop, corridor, lab)
```

---

## 2. Current Implementation & Verification Status

| Area | Component | Status | Evidence / Next Action |
|---|---|---|---|
| **Core Workbench** | `core/*.m` (8 modules) + `databases/esp32_sfr.json` | **Done & Verified** | `test_workbench` passes 6/6 offline assertions; zero experiment or JSON config leaks inside `core/`. |
| **Firmware Libs** | `wb_serial_reg.h`, `wb_espnow_link.h`, `wb_wifi_reg.h` | **Done & Verified** | Arduino-ESP32 Core 3.x compliant (`ledcAttach`, `wifi_tx_info_t*`, `esp_now_recv_info_t*`, `ESP_LOG_NONE`). |
| **AGV Firmware** | `agv_pins.h`, `agv_core.h`, 4 deployment `.ino` sketches | **Done & Bench-Run** | Dual-ESP32 ESP-NOW link verified in logged bench runs: **2.53–2.61 ms** air RTT, **29.3–47.7 ms** full MATLAB loop, live ISR encoder counts, FSM states `1`/`2`/`5` verified. |
| **AGV MATLAB UI** | `agv_bus.m`, `agv_mapper.m`, `agv_report.m`, `agv_bench_test.m` | **Done & Verified** | Bitfield pack/decode & report math verified in `test_workbench`; `.mat`/`.csv` auto-export tested on live runs. |
| **Digital Twin HIL** | `agv_dut_node`, `agv_sim_node`, `run_wire_audit`, `twin_explorer`, `twin_maps` | **Done & Aligned** | Pinout aligned to Rev 5.2a; plain-MATLAB arenas (`workshop`, `corridor`, `lab`) replace legacy JSON maps. |
| **Physical Sonar** | HC-SR04 live acoustic echo on Sensorboard Rev 1.0 | **Pending Bench Check** | Earlier bench logs ran without acoustic target/echo (`3000 mm`); run `agv_bench_test('ultrasonic','COMx')` with `JP1/JP2=1-2` and `L1-3V3` ON. |
| **Floor Calibration** | Wheel diameter `C`, track width `b`, L/R PWM deadband & trim | **Pending Bench Tuning** | Firmware defaults set (`65 mm`, `145 mm`, `28%`, `100%`); tune via `agv_bench_test('deadband')` & `'straight'` on charged 18650 (`> 3.9 V`). |
| **Final Demo Proof** | 150×150 cm 90° corner wall map, 1–2p PDF, `.txt` code bundle, video | **In Progress** | Milestones: Interim `12.01.2027` · Upload `31.01.2027 23:59` · Final Demo `03.02.2027 08:30`. |

---

## 3. Quick Start (MATLAB R2026b / R2023b+)

### Prerequisites
- **MATLAB** with `serialport` and `tcpclient` support (no MathWorks Arduino Support Package required).
- **`arduino-cli`** installed on `PATH` (or in `C:\Program Files\Arduino CLI\`) with Espressif `esp32:esp32` Core 3.x installed.

### Step 1 — Initialize Core & Run Offline Self-Test
```matlab
init_workbench;        % Loads core/ ONLY
test_workbench;        % Runs 6/6 offline assertions (boundary, build parser, codec, report, twin maps)
```

### Step 2 — Flash Green-AGV Dual-Board Wireless Stack
```matlab
esp32_cli('scan');
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_master_bridge.ino', 'COM8');   % PC USB-C bridge
esp32_cli('flash', 'experiments/classroom_agv/firmware/agv_robot_node.ino',    'COM16');  % On-board AGV Slave
```

### Step 3 — Run Bench Verification & Launch Live 2D Room Mapper
```matlab
addpath('experiments/classroom_agv/ui');
agv_bench_test('all', 'COM8');   % Lift wheels off floor, 18650 switch ON, place target < 2 m ahead
agv_mapper('COM8');              % WASD/Arrows=Drive | C=Scan | Space=IDLE/Clear | R=Reset | E=Save MAT/CSV
```

### Alternative Modes
- **Single-board Wi-Fi SoftAP backup**: flash `agv_wifi_master.ino` and call `agv_mapper('wifi')` (joins `GreenAGV_AP` at `192.168.4.1:3333`).
- **Single-board tethered USB bench**: flash `agv_usb_master.ino` and call `agv_mapper('COM16')`.
- **Two-ESP32 Digital Twin HIL**: see [experiments/digital_twin/README.md](experiments/digital_twin/README.md).

---

## 4. Green-AGV Rev 5.2a Hardware & Jumper Reference

All hardware pins live exclusively in [experiments/classroom_agv/firmware/agv_pins.h](experiments/classroom_agv/firmware/agv_pins.h):

| Subsystem | ESP32 GPIO | Required Jumper Setting | Implementation Details |
|---|---|---|---|
| **Motor Left (`TC78H611`)** | `D4` (fwd), `D2` (rev) | Direct | 2 kHz, 10-bit LEDC PWM; 18650 battery switch **ON** (~9 V `+VMOT`) |
| **Motor Right (`TC78H611`)** | `D12` (fwd), `D13` (rev) | Direct | Mirror-mounted TT gearmotor; `D12` must stay LOW at boot (strapping pin) |
| **Encoders L / R (`ITR9608`)** | `D19` (L), `D18` (R) | Direct (`74HC14D`) | 1-ch optical, 20 slots = **40 edges/rev** (`CHANGE` ISR); sign inferred from PWM dir |
| **HC-SR04 Ultrasonic** | `D27` (TRIG), `D26` (ECHO) | Sensorboard `JP2=1-2`, `JP1=1-2` | Non-blocking echo ISR (`esp_timer_get_time`), 60 ms poll, 3-sample median filter |
| **Buzzer (`D32`)** | `D32` (PWM 40% duty) | Main `JP3=2-3` + Sens `JP5=1-2` | Set `AGV_BUZZER_EN 0` in `agv_pins.h` to reclaim `D32` for `SENS_M` |
| **Front White LEDs** | `D25` (FL), `D33` (FR) | Direct | Solid in `MANUAL_DRIVE`; slow/fast blink in `SCAN` |
| **Rear Red LEDs** | `D14` (RR), `D23` (RL) | Mainboard `JP4=1-2` | Solid in `OBSTACLE_STOP` & reverse; 4 Hz blink in `WATCHDOG_FAULT` |
| **Push-Buttons T1 / T2** | `D5` (T1), `D15` (T2) | Mainboard `JP5=1-2` | `T1` clears watchdog fault; `T2` triggers immediate hardware E-Stop (`IDLE_SAFE`) |
| **Floor Reflective L / R** | `D34` (L), `D35` (R) | Mainboard `JP1=1-2`, `JP2=1-2` | Input-only GPIOs (no internal pull-up/down); threshold set by trimmer `R13` (~1.55 V) |

---

## 5. Module Documentation

- **[core/README.md](core/README.md)** — Detailed architecture and API reference for every generic MATLAB module (`esp32_cli`, `wb_build`, `wb_cfg`, `wb_log`, `wb_paths`, `wb_reg`, `wb_serial`, `wb_sfr`).
- **[firmware/README.md](firmware/README.md)** — Reusable ESP32 C++ libraries (`wb_serial_reg`, `wb_espnow_link`, `wb_wifi_reg`), ASCII/binary wire formats, and templates.
- **[experiments/classroom_agv/README.md](experiments/classroom_agv/README.md)** — Green-AGV Rev 5.2a 2D Room Mapper register map, 6-state FSM, and bench test guide.
- **[experiments/digital_twin/README.md](experiments/digital_twin/README.md)** — Two-ESP32 Hardware-in-the-Loop Digital Twin setup and wire audit.
- **[AGENTS.md](AGENTS.md)** — Repository invariants and coding rules for external AI models and contributors.
