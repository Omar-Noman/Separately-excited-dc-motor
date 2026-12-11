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

These parameter values are adopted from the reference course report listed in [References](References.md). They are not claimed to be independently measured or manufacturer-verified values.

## Mathematical model

The field-circuit equation is:

\[
L_{FF}\frac{di_f}{dt}=V_f-r_f i_f
\]

The armature-circuit equation is:

\[
L_{AA}\frac{di_a}{dt}=V_a-r_a i_a-L_{AF}i_f\omega
\]

The back EMF and electromagnetic torque are:

\[
E_b=L_{AF}i_f\omega, \qquad T_e=L_{AF}i_f i_a
\]

The mechanical equation is:

\[
J\frac{d\omega}{dt}=T_e-B_m\omega-T_L
\]

Angular displacement is calculated from:

\[
\frac{d\theta}{dt}=\omega
\]

## Repository structure

```text
Separately-excited-dc-motor/
├── README.md
├── References.md
├── MATLAB/
│   ├── dc_motor_from_report.m
│   └── build_dc_motor_simulink_models.m
├── Simulink/
│   ├── DC_Motor_Open_Loop_Report.slx       # Add from MATLAB Online
│   └── DC_Motor_PI_Control_Report.slx      # Add from MATLAB Online
├── Results/                                # Add exported plots and screenshots
└── Report/                                 # Add your final project report
```

## How to run

### 1. Numerical MATLAB simulation

Open MATLAB Online or desktop MATLAB. Set the Current Folder to the repository folder, then open and run:

```matlab
dc_motor_from_report
```

The script runs the open-loop and PI-controlled numerical simulations and produces response plots.

### 2. Generate the Simulink models

Run:

```matlab
build_dc_motor_simulink_models
```

The script creates and saves:

- `DC_Motor_Open_Loop_Report.slx`
- `DC_Motor_PI_Control_Report.slx`

Move or save the generated `.slx` files into the `Simulink/` folder before uploading them to GitHub. Open each model and run it to inspect its Scope outputs.

### 3. Add results and report

Export your actual simulation plots as PNG files into `Results/`. Add your completed technical report PDF into `Report/`. Do not add screenshots or numerical results that you have not generated and checked yourself.

## Reference benchmarks

The reference report gives approximate benchmarks of:

| Quantity | Reference value |
|---|---:|
| Open-loop field current | 8.39 A |
| Open-loop speed | 697.7 rad/s |
| Closed-loop speed | 599.4 rad/s |
| Closed-loop armature voltage | 20.7 V |

Treat these as comparison values, not guaranteed outputs. Record your own MATLAB/Simulink results and discuss any differences. The source report contains a small inconsistency between its theoretical closed-loop armature-current calculation (about 44.7 A) and a later stated simulation value (46.3 A); verify the value obtained from your model rather than copying both as if they agreed.

## Scope and limitations

- This is a simulation-based study, not a physical motor prototype or laboratory test.
- Field excitation is modeled dynamically using the field resistance and inductance.
- The PI controller output is saturated between 0 V and 24 V. The simple implementation does not include a dedicated anti-windup mechanism.
- The adopted parameters are taken from the cited reference report. Their physical provenance should be described accurately in the final report.

## Author

Omar Noman — Electromechanical Energy Conversion Course Project.

## License

No license has been selected. Unless a license is added, the repository's default copyright applies; others do not automatically receive permission to reuse the code.
