# Hardware-in-the-Loop Digital Twin (`digital_twin`)

Two-ESP32 hardware-in-the-loop setup for testing AGV firmware without the physical chassis. Board A runs the device under test (`agv_dut_node.ino`); Board B (`agv_sim_node.ino`) captures motor PWM from Board A and synthesizes encoder edges, HC-SR04 echo pulses, and floor-sensor states over physical jumper wires.

Pin assignments for both boards live in [firmware/twin_pins.h](firmware/twin_pins.h).

## Folder Contents

- `firmware/twin_pins.h` — Shared DUT and SIM GPIO definitions (aligned to Rev 5.2a).
- `firmware/agv_dut_node.ino` — Board A (DUT): motor PWM, encoder/echo ISRs, and midpoint odometry.
- `firmware/agv_sim_node.ino` — Board B (SIM): PWM duty/frequency capture plus encoder and echo pulse synthesis.
- `ui/run_wire_audit.m` — Checks the 5 wired groups between DUT and SIM (Motor L/R PWM, LEDs, line sensors, sonar).
- `ui/twin_explorer.m` — Raycast simulator and occupancy grid UI driving both boards over serial.
- `ui/twin_maps.m` — Virtual arenas (`workshop`, `corridor`, `lab`).

## Usage (MATLAB)

```matlab
init_workbench;

esp32_cli('flash', 'experiments/digital_twin/firmware/agv_dut_node.ino', 'COM8');
esp32_cli('flash', 'experiments/digital_twin/firmware/agv_sim_node.ino', 'COM9');

addpath('experiments/digital_twin/ui');
run_wire_audit('COM8', 'COM9');
twin_explorer('COM8', 'COM9', 'workshop', false);
```
