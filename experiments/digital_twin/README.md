# Hardware-in-the-Loop Digital Twin (`digital_twin`)

Two-board hardware-in-the-loop setup for testing AGV firmware without the physical chassis. Board A runs the device under test (`device_node.ino`); Board B (`simulator_node.ino`) captures motor PWM from Board A and synthesizes encoder edges, HC-SR04 echo pulses, and floor-sensor states over physical jumper wires.

Both `device_node.ino` and `simulator_node.ino` compile and run on **ESP32-WROOM-32**, **Arduino Nano (ATmega328P)**, and **STM32 Nucleo-F446RE** via conditional board blocks in [firmware/twin_pins.h](firmware/twin_pins.h).

> **Voltage Warning:** ESP32 and STM32 GPIOs are **3.3 V** logic (note STM32 has mostly 5 V-tolerant pins except analog/boot pins, whereas ESP32 GPIOs are strictly 3.3 V max). An Arduino Nano outputs **5 V** TTL signals — use a resistor voltage divider or bi-directional logic level shifter on every signal wire if pairing a 5 V Nano with an ESP32! Keep pairs at the same voltage when wiring directly.

## Folder Contents

- `firmware/twin_pins.h` — Shared Device and Simulator GPIO definitions for ESP32 (Rev 5.2a aligned), AVR Nano, and STM32 Nucleo-F446RE.
- `firmware/device_node.ino` — Board A (Device): motor PWM, encoder/echo ISRs (`PCINT` on AVR, `EXTI` on STM32/ESP32), and midpoint odometry.
- `firmware/simulator_node.ino` — Board B (Simulator): PWM duty/frequency capture plus encoder and echo pulse synthesis.
- `interface/wire_audit.m` — Architecture-aware wire verification (`R`/`W` on hardware GPIO registers) across the 5 wired groups (Motor L/R PWM, LEDs, line sensors, sonar).
- `interface/twin_explorer.m` — Raycast simulator and occupancy grid UI driving both boards over serial.
- `interface/twin_maps.m` — Virtual arenas (`workshop`, `corridor`, `lab`).

## Pin Mapping Summary

| Signal Group | ESP32 (Device / Sim) | Arduino Nano (`D2..D13`, `A0..A4`, 1:1) | Nucleo-F446RE (`D2..D13`, `A0..A4`, 1:1) |
|---|---|---|---|
| Motor L (`FWD, REV`) | `4, 2` / `4, 2` | `D5, D6` | `D5, D6` |
| Motor R (`FWD, REV`) | `12, 13` / `12, 13` | `D9, D10` | `D9, D10` |
| Encoders (`L, R`) | `19, 18` / `19, 18` | `D2, D3` | `D2, D3` |
| Ultrasonic (`TRIG, ECHO`) | `26, 27` / `26, 27` | `D7, D4` | `D7, D4` |
| Line Sensors (`L, M, R`) | `34, 32, 35` / `16, 32, 17` | `D8, D11, D12` | `D8, D11, D12` |
| Buttons (`T1, T2`) | `5, 15` / `5, 15` | `D13, A0` | `D13, A0` |
| LEDs (`FL, FR, RR, RL`) | `25, 33, 14, 23` / `25, 33, 14, 23` | `A1, A2, A3, A4` | `A1, A2, A3, A4` |

## Usage (MATLAB)

```matlab
initialize_workbench;

% Flash Device board (e.g., ESP32 on COM8 or /dev/ttyUSB0)
command_line('board', 'esp32');
command_line('flash', 'experiments/digital_twin/firmware/device_node.ino', 'COM8');

% Flash Simulator board (e.g., Nucleo-F446RE on MassStorage + COM17, or second ESP32/Nano)
command_line('board', 'stm32_nucleo_f446re');
command_line('flash', 'experiments/digital_twin/firmware/simulator_node.ino', 'auto');

addpath('experiments/digital_twin/interface');
wire_audit('COM8', 'COM17');
twin_explorer('COM8', 'COM17', 'workshop', false);
```
