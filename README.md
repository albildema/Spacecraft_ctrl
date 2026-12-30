# Spacecraft Dynamics and Control Systems

MATLAB and Simulink implementations developed for the **Spacecraft Dynamics and Control Systems** course (A.Y. 2026/2027).

This repository contains a collection of spacecraft dynamics, attitude determination and control exercises developed as part of the course.

## Project Status

| Exercise | Description | Status |
|---|---|---|
| Exercise 1 | Rigid-Body Dynamics with Quaternions | Completed |
| Exercise 2 | State-Feedback Attitude Controller with PWPF Modulation | Completed |
| Exercise 3 | LQR Attitude Control with Reaction Wheels | Completed |
| Exercise 4 | Hohmann Transfer with Sliding Mode Control | Completed |

## Repository Structure

```text
Spacecraft_ctrl/
│
├── README.md
├── Exercise_1/   ex_1.m, ex_sim_1.slx
├── Exercise_2/   ex_2.m, ex_sim_2.slx
├── Exercise_3/   ex_3.m, ex_sim_3.slx
└── Exercise_4/   ex_4.m, ex_sim_4.slx
```

## Exercise 1 — Rigid-Body Dynamics with Quaternions

Implementation of spacecraft rigid-body attitude dynamics in MATLAB and Simulink.

The exercise includes:
- Euler's rotational equations of motion.
- Quaternion kinematics and quaternion norm-error evaluation.
- Attitude representation through the Euler rotation matrix.
- Angular momentum and rotational kinetic energy calculations.

**Initial conditions and parameters:**

| Parameter | Value |
|---|---|
| Initial angular velocity | `[0, 0.1, 0.2] rad/s` |
| Initial quaternion | `[0.5, 0.5, 0.5, 0.5]` |
| Principal moments of inertia | `Ix = 10`, `Iy = 15`, `Iz = 20 kg·m²` |
| External torque | `[0, 0, 0] N·m` |
| Simulation duration | `60 s` |

## Exercise 2 — State-Feedback Attitude Controller with PWPF Modulation

Design and simulation of a spacecraft attitude-control system using state feedback and a Pulse-Width/Pulse-Frequency (PWPF) modulator.

The exercise includes:
- State-feedback controller design.
- Ideal control with torque saturation.
- Realistic actuator modelling using PWPF modulation.
- Comparison between ideal and modulated responses.
- Selection of PWPF parameters subject to actuator constraints.

**System parameters and requirements:**

| Parameter | Value |
|---|---|
| Moment of inertia, `J` | `10 kg·m²` |
| Natural frequency, `ωn` | `0.2 rad/s` |
| Damping ratio, `ζ` | `1.5` |
| Maximum control torque, `Umax` | `2 N·m` |
| Initial attitude, `θ0` | `0°` |
| Desired attitude, `θdes` | `30°` |
| Minimum thruster on-time | `20 ms` |
| Dead-band amplitude | `±0.25°` |

**Controller gains:**

| Parameter | Value |
|---|---|
| Proportional gain, `K2` | `0.4` |
| Derivative gain, `K1` | `6.0` |

**Designed PWPF parameters:**

| Parameter | Value |
|---|---|
| Activation threshold, `Uon` | `0.45` |
| Deactivation threshold, `Uoff` | `0.15` |
| Filter gain, `k` | `103.1324` |
| Filter time constant, `τ` | `14.4280 s` |
| Verified thruster on-time | `0.021 s` |

The designed PWPF parameters satisfy the specified dead-band and minimum thruster on-time requirements.

## Exercise 3 — LQR Attitude Control with Reaction Wheels

Attitude maneuver from `[40, -30, 20] deg` to zero with an LQR controller and four reaction wheels in pyramid configuration.

| Result | Value | Requirement |
|---|---|---|
| Steady-state error | `0.19 deg` | `0.5 deg` |
| Maximum wheel momentum | `0.083 kg·m²/s` | `0.12 kg·m²/s` |

## Exercise 4 — Hohmann Transfer with Sliding Mode Control

Impulsive, open-loop and closed-loop Hohmann transfer with Hill's equations. The closed loop uses a boundary-layer sliding mode controller and the PWPF modulator.

| Parameter | Value |
|---|---|
| Shooting times, `t1`, `t2` | `568.8 s`, `6608 s` |
| Open-loop thruster on-time | `13.0 s` |
| `λ`, boundary layer | `0.02`, `0.02` |
| `Uon`, `Uoff`, `Kf` | `0.5`, `0.4`, `2` |

| Result | Value | Requirement |
|---|---|---|
| Steady-state position error | `0.25 m` | `1 m` |
| Total `Δv` | `0.34 m/s` | `0.5 m/s` |
| Minimum thruster on-time | `0.06 s` | `0.02 s` |

## Requirements

- MATLAB
- Simulink

## How to Run

1. Clone or download this repository.
2. Open MATLAB and set the folder of the exercise as the current working directory.
3. Run the MATLAB script corresponding to the desired exercise:
   - `ex_1.m`
   - `ex_2.m`
   - `ex_3.m`
   - `ex_4.m`
4. After running the script, the corresponding Simulink model can be opened:
   - `ex_sim_1.slx`
   - `ex_sim_2.slx`
   - `ex_sim_3.slx`
   - `ex_sim_4.slx`

The MATLAB scripts initialize the simulation parameters, calculate the required controller or model parameters, and execute the corresponding Simulink models where applicable.

Make sure all required files are available in the MATLAB path before running the simulations.

## Results

The simulations are used to evaluate spacecraft dynamics and control-system performance.

- **Exercise 1:** Angular velocity, quaternion evolution, quaternion error, angular momentum and rotational kinetic energy.
- **Exercise 2:** Control torque, applied torque, attitude angle and angular velocity, including the comparison between ideal and PWPF-modulated control.
- **Exercise 3:** Euler angles, angular velocity, torque and angular momentum of the reaction wheels.
- **Exercise 4:** Ideal trajectory, open-loop and closed-loop tracking errors, control input and applied force.

---

*Course: Spacecraft Dynamics and Control Systems — Academic Year 2026/2027.*
