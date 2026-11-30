# Hardware-in-the-Loop Digital Twin (`digital_twin`)

Two-ESP32 hardware-in-the-loop verification harness (`Board A = DUT`, `Board B = SIM`).
Hardware pins live in [firmware/twin_pins.h](firmware/twin_pins.h); the MATLAB UI lives in [ui/](ui/) with zero dependency on other experiments.

## Quick Start (MATLAB)
```matlab
init_workbench;
esp32_cli('flash', 'experiments/digital_twin/firmware/agv_dut_node.ino', 'COM8');
esp32_cli('flash', 'experiments/digital_twin/firmware/agv_sim_node.ino', 'COM9');

addpath('experiments/digital_twin/ui');
run_wire_audit('COM8', 'COM9');
twin_explorer('COM8', 'COM9', 'workshop', false);
```
