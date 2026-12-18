# Effect of Sweep on Divergence and Flutter Speed

## Overview

This repository contains a MATLAB application that brings together four programmes developed to study the aeroelastic behaviour of straight and swept wings in a progressive way.

The analysis starts from a standard 2-DoF straight-wing model, with heave and pitch as the two degrees of freedom. The model is then extended to swept wings over a range of sweep angles, covering backward-swept, unswept and forward-swept configurations. Further stages add divergence and flutter analyses, and finally a third degree of freedom, introduced through a second assumed bending shape, giving a 3-DoF model.

## Repository Structure

The application combines the following four stages.

### 1. 2-DoF straight-wing model (`prog.m`)

Standard 2-DoF straight-wing model with two degrees of freedom:
- Heave (bending): one assumed bending shape;
- Pitch (torsion): one assumed torsional shape.

Damping ratios and frequencies are computed over a range of airspeeds.

### 2. 2-DoF swept-wing model (`prog2.m`)

Extension of the straight-wing formulation to swept wings, including the effect of the sweep angle on the static aeroelastic stiffness. At zero sweep the model should reduce to the straight-wing case; this check is to be confirmed in MATLAB.

### 3. Swept-wing divergence and flutter analysis (`prog3.m`)

Extension of the swept-wing model to find the divergence and flutter speeds as functions of the sweep angle.

### 4. Swept-wing model with a third degree of freedom (`prog4.m`)

Introduction of a second assumed bending shape, giving a 3-DoF model. The generalised matrices are obtained with the Rayleigh–Ritz method.

## Main Features

- Progressive development from straight to swept wing;
- Bending–torsion aeroelastic model;
- Backward-swept and forward-swept configurations;
- Damping ratio and frequency against airspeed;
- Divergence and flutter speeds against sweep angle;
- Extension from a 2-DoF to a 3-DoF model;
- Interactive MATLAB application for computation, plots and export.

## Application Controls

| Control | Function |
|---|---|
| Registration number | Sets the structural parameters EI, GJ and the position of the elastic axis (see Model Parameters) |
| Model | Selects the straight-wing 2-DoF, swept 2-DoF or swept 3-DoF model |
| Maximum speed | Upper limit of the speed range [m/s] |
| Speed step | Speed increment [m/s] |
| Sweep angle | Angle used for the V-f and V-g plots, from −30° to +30° in 5° steps (disabled for the straight-wing model) |
| Show legend | Shows or hides the plot legends |
| Compute | Runs the analysis for the selected model |
| Export | Saves the results and figures in the working folder |
| Speed for table | Speed at which the frequency and damping table is shown |

## Requirements

- MATLAB R2024b or later (latest release recommended)
- No additional toolboxes required (base MATLAB only)

## How to Run

1. Download or clone the repository.
2. Open MATLAB.
3. Type `app_aeroelastic` in the Command Window.
4. Select the model.
5. Set the parameters and press **Compute**.

## Export Files

Pressing **Export** saves the following files in the working folder:

- `results.txt`: divergence and flutter speeds against sweep angle (header only for the straight-wing model);
- `freq_damp.txt`: frequencies and damping ratios of all modes against speed, at the selected sweep angle;
- `critical_speeds.png`: divergence and flutter speeds against sweep angle;
- `freq_vs_speed.png`: frequency against speed;
- `damping_vs_speed.png`: damping ratio against speed.

## Model Parameters

Fixed parameters:

| Symbol | Value | Meaning |
|---|---|---|
| s | 7.5 m | Projected semi-span |
| c | 2 m | Chord |
| m | 100 kg/m | Mass per unit span |
| ρ | 1.225 kg/m³ | Air density |
| a | 2π | Lift-curve slope |
| M_θ̇ | −1.2 | Unsteady pitch-rate term |
| ζ | 1 % | Structural damping ratio (Rayleigh) |

Parameters that depend on the registration number, using its last three digits d1, d2, d3:

- Elastic-axis position: x_f = (0.400 + 0.015·d1)·c
- Bending stiffness: EI = (0.75 + 0.06·d3)·6.0×10⁷
- Torsional stiffness: GJ = (0.75 + 0.06·d2)·2.0×10⁶

For the registration number 2211346: d1 = 6, d2 = 4, d3 = 3.

## Assumptions

- Strip theory: the aerodynamic loads are computed per unit span with a 2D approximation.
- Aerodynamic integrals are taken over the projected span s, while the structural model uses the structural span s₀ = s/cos Λ (following the convention in the reference book).
- The unswept aerodynamic damping of the reference book is used for the straight wing.
- The sweep-dependent aerodynamic damping used for the swept models is an extension derived in this work. It is not in the reference book, and it has not been verified against experiments.
- M_θ̇ = −1.2 is constant for all configurations; wake effects are neglected.
- Structural damping is proportional (Rayleigh) with a damping ratio of 1 % in both modes.
- Divergence is the first airspeed at which det(K) changes sign.
- Flutter is the first airspeed at which an oscillatory mode (frequency above 0.1 Hz) reaches zero damping, accepted only if it is below the divergence speed.
- Modes are tracked by the nearest frequency from one speed to the next.

## Limitations

- The swept-wing flutter results are an extension of the reference formulation and have not been validated against experimental data.
- The sweep-dependent damping term is a modelling choice of this work; results for flutter with sweep should be read with this in mind.
- Results depend on the registration-number parameters and on the speed step.
- Flutter is not detected for the straight-wing model within the default speed range in all cases.

## References

- Wright, J. R. and Cooper, J. E., *Introduction to Aircraft Aeroelasticity and Loads*. Equations used: 7.42 (aerodynamic integration), 7.44 (swept aerodynamic stiffness), 7.45 (divergence speed), 10.8 (inertia matrix), 10.9 (stiffness matrix), 10.14 (unswept aerodynamic damping).

## Purpose

The application provides a single framework for studying how wing sweep and model complexity affect aeroelastic stability, and for comparing the results of the different modelling stages.

---

*This project was developed for the Structural Dynamics and Aeroelasticity course, Master's Degree programme in Aerospace Engineering, University of Padua.*
