# Spacecraft Dynamics and Control Systems

MATLAB and Simulink implementations developed for the **Spacecraft
Dynamics and Control Systems** course (A.Y. 2026/2027).

The repository contains two exercises covering spacecraft attitude
dynamics and attitude control.

## Repository Contents

  -----------------------------------------------------------------------
  File                                Description
  ----------------------------------- -----------------------------------
  `ex_1.m`                            MATLAB implementation of rigid-body
                                      dynamics using quaternions

  `ex_2.m`                            MATLAB implementation of a
                                      state-feedback attitude controller
                                      with PWPF modulation

  `exer_1_sim.slx`                    Simulink model for Exercise 1

  `exer_2_sim.slx`                    Simulink model for Exercise 2

  `README.md`                         Project documentation
  -----------------------------------------------------------------------

## Exercise 1 --- Rigid-Body Dynamics with Quaternions

Implementation of spacecraft rigid-body attitude dynamics in MATLAB and
Simulink.

The exercise includes: - Euler's rotational equations of motion. -
Quaternion kinematics and quaternion norm-error evaluation. - Attitude
representation through the Euler rotation matrix. - Angular momentum and
rotational kinetic energy calculations.

**Initial conditions and parameters:**

  Parameter                                                        Value
  ------------------------------ ---------------------------------------
  Initial angular velocity                         `[0, 0.1, 0.2] rad/s`
  Initial quaternion                              `[0.5, 0.5, 0.5, 0.5]`
  Principal moments of inertia     `Ix = 10`, `Iy = 15`, `Iz = 20 kg·m²`
  External torque                                        `[0, 0, 0] N·m`
  Simulation duration                                             `60 s`

## Exercise 2 --- State-Feedback Attitude Controller with PWPF Modulation

Design and simulation of a spacecraft attitude-control system using
state feedback and a Pulse-Width/Pulse-Frequency (PWPF) modulator.

The exercise includes: - State-feedback controller design. - Ideal
control with torque saturation. - Realistic actuator modelling using
PWPF modulation. - Comparison between ideal and modulated responses. -
Selection of PWPF parameters subject to actuator constraints.

**System parameters and requirements:**

  Parameter                                Value
  -------------------------------- -------------
  Moment of inertia, `J`              `10 kg·m²`
  Natural frequency, `ωn`            `0.2 rad/s`
  Damping ratio, `ζ`                       `1.5`
  Maximum control torque, `Umax`         `2 N·m`
  Initial attitude, `θ0`                    `0°`
  Desired attitude, `θdes`                 `30°`
  Minimum thruster on-time               `20 ms`
  Dead-band amplitude                   `±0.25°`

## Requirements

-   MATLAB
-   Simulink

## How to Run

1.  Clone or download this repository.
2.  Open MATLAB and set the repository folder as the current working
    directory.
3.  Run `ex_1.m` or `ex_2.m` to execute the corresponding MATLAB
    exercise.
4.  Open `exer_1_sim.slx` or `exer_2_sim.slx` in Simulink to run the
    corresponding model.

Make sure all repository files are in the MATLAB path before running the
simulations.

## Results

The simulations are used to evaluate spacecraft attitude dynamics and
controller performance.

Exercise 1: angular velocity, quaternion evolution, quaternion error,
angular momentum and kinetic energy.

Exercise 2: control torque, applied torque, attitude angle and angular
velocity, including the comparison between ideal and PWPF-modulated
control.

------------------------------------------------------------------------

*Course: Spacecraft Dynamics and Control Systems --- Academic Year
2026/2027.*
