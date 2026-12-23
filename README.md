# self-balancing-robot
Modelling and control of a self-balancing robot in MATLAB/Simulink, developed as a bachelor thesis.

![Self-balancing robot](media/self-balancing-robot.jpg)

The project consisted of:
- Chassis design and components choice
- Modelling of the physical system to obtain its mathematical model
- Design of a cascade-control system
- Implementation of the control system in Matlab Simulink
- Testing and reinforcing the control system to withstand disturbances

## Contents

| File | Description |
|---|---|
| `scripts/Self_balancing_robot.m` | Parameters, transfer functions, controller design and discretisation (comments in Italian) |
| `models/Sim_cascata_discreto.slx` | Simulation of the discrete cascade control (saved with R2018a) |
| `models/POS_Balancing.slx` | Model for the real robot (saved with R2020b) |

## Hardware

Arduino MKR1000, MKR Motor Carrier, BNO055 IMU, DC motors with encoders.

## Requirements

- MATLAB and Simulink (R2020b or later for both models)
- Control System Toolbox
- Simulink Support Package for Arduino Hardware, including the libraries for the hardware above

## How to run

1. Run `scripts/Self_balancing_robot.m` to create the workspace variables used by the models.
2. Open a model in `models/` and simulate it, or deploy `POS_Balancing.slx` to the board.
