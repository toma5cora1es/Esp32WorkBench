# Hardware-in-the-Loop Digital Twin (`digital_twin`)

Two-ESP32 hardware-in-the-loop setup for testing AGV firmware without the physical chassis. Board A runs the device under test (`device_node.ino`); Board B (`simulator_node.ino`) captures motor PWM from Board A and synthesizes encoder edges, HC-SR04 echo pulses, and floor-sensor states over physical jumper wires.

Pin assignments for both boards live in [firmware/twin_pins.h](firmware/twin_pins.h).

## Folder Contents

- `firmware/twin_pins.h` — Shared Device and Simulator GPIO definitions (aligned to Rev 5.2a).
- `firmware/device_node.ino` — Board A (Device): motor PWM, encoder/echo ISRs, and midpoint odometry.
- `firmware/simulator_node.ino` — Board B (Simulator): PWM duty/frequency capture plus encoder and echo pulse synthesis.
- `interface/wire_audit.m` — Checks the 5 wired groups between Device and Simulator (Motor L/R PWM, LEDs, line sensors, sonar).
- `interface/twin_explorer.m` — Raycast simulator and occupancy grid UI driving both boards over serial.
- `interface/twin_maps.m` — Virtual arenas (`workshop`, `corridor`, `lab`).

## Usage (MATLAB)

```matlab
initialize_workbench;

command_line('flash', 'experiments/digital_twin/firmware/device_node.ino',    'COM8');
command_line('flash', 'experiments/digital_twin/firmware/simulator_node.ino', 'COM9');

addpath('experiments/digital_twin/interface');
wire_audit('COM8', 'COM9');
twin_explorer('COM8', 'COM9', 'workshop', false);
```
