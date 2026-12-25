# self-balancing-robot
Modelling and control of a self-balancing robot in MATLAB/Simulink, developed as a bachelor thesis.

![Self-balancing robot](media/self-balancing-robot.jpg)

The project consisted of:
- Chassis design and components choice
- Modelling of the physical system to obtain its mathematical model
- Design of a cascade-control system
- Implementation of the control system in Matlab Simulink
- Testing and reinforcing the control system to withstand disturbances

<table align="center">
  <tr>
    <td width="50%">
      <video src="https://github.com/user-attachments/assets/f04b3116-581c-4e10-b61b-07076ef79714" controls></video>
    </td>
    <td width="50%">
      <video src="https://github.com/user-attachments/assets/bb151e18-c132-403a-82d7-462965051efc" controls></video>
    </td>
  </tr>
</table>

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
