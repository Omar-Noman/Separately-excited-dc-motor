# Separately Excited DC Motor: Modelling and PI Speed Control

A MATLAB/Simulink course project that models a separately excited DC motor supplying a constant-torque load. The project includes a numerical MATLAB implementation, automatically generated Simulink open-loop and closed-loop models, and performance analysis using a PI speed controller.

## Project objectives

- Model the field circuit, armature circuit, and mechanical dynamics.
- Simulate the motor's open-loop start-up and steady-state behaviour.
- Validate the model against steady-state calculations.
- Regulate motor speed using a PI controller with a limited armature voltage.
- Compare open-loop and closed-loop performance.

## Motor configuration and operating point

- Motor: separately excited DC motor
- Load: constant torque, `TL = 1.5 N·m`
- Field supply: `Vf = 12 V`
- Open-loop armature supply: `Va = 24 V`
- Closed-loop reference speed: `ωref = 600 rad/s`
- PI controller: `Kp = 0.035`, `Ki = 0.015`
- Controller output limits: `0–24 V`
- Simulation duration: `20 s`

## Model parameters

| Parameter | Symbol | Value | Unit |
|---|---:|---:|---|
| Armature resistance | `ra` | 0.013 | Ω |
| Armature inductance | `LAA` | 0.010 | H |
| Field resistance | `rf` | 1.43 | Ω |
| Field inductance | `LFF` | 0.167 | H |
| Mutual inductance | `LAF` | 0.004 | H |
| Moment of inertia | `J` | 0.21 | kg·m² |
| Viscous friction coefficient | `Bm` | 1.074 × 10⁻⁶ | N·m·s/rad |







| Quantity | Reference value |
|---|---:|
| Open-loop field current | 8.39 A |
| Open-loop speed | 697.7 rad/s |
| Closed-loop speed | 599.4 rad/s |
| Closed-loop armature voltage | 20.7 V |

Conclusion
For a medium constant-torque load of 1.5 N·m, the separately excited DC motor with independent field and armature supplies is the most suitable configuration: the field current stays at about 8.39 A, the flux is approximately constant and the torque is controlled through the armature current.
The open-loop simulation gives a steady-state speed of 697.7 rad/s, equal to the analytical value, which validates the model.
A P controller is not sufficient; the PI controller brings the speed to 599.4 rad/s, practically equal to the 600 rad/s reference, with an armature voltage of about 20.7 V, in agreement with the theoretical value.

Simulink models
File	Content
simulink/dc_motor_open_loop.slx	open-loop model (V_a = 24 V, V_f = 12 V, T_L = 1.5 N·m)
simulink/dc_motor_pi_control.slx	closed-loop model with PI controller and saturation
Open a model in MATLAB/Simulink and run it (simulation time 20 s).

## Scope and limitations

- This is a simulation-based study, not a physical motor prototype or laboratory test.
- Field excitation is modeled dynamically using the field resistance and inductance.
- The PI controller output is saturated between 0 V and 24 V. The simple implementation does not include a dedicated anti-windup mechanism.
- The adopted parameters are taken from the cited reference report. Their physical provenance should be described accurately in the final report.

## Author

Omar Noman — Electromechanical Energy Conversion Course Project.


