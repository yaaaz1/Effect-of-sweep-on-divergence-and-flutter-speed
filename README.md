# Effect of Sweep on Divergence and Flutter Speed

## Table of Contents

- [Overview](#overview)
- [Repository Structure](#repository-structure)
  - [1. 2-DOF straight-wing model](#1-2-dof-straight-wing-model-progm)
  - [2. 2-DOF swept-wing model](#2-2-dof-swept-wing-model-prog2m)
  - [3. Swept-wing flutter and divergence analysis](#3-swept-wing-flutter-and-divergence-analysis-prog3m)
  - [4. Swept-wing model with an additional degree of freedom](#4-swept-wing-model-with-an-additional-degree-of-freedom-prog4m)
- [Main Features](#main-features)
- [Requirements](#requirements)
- [Getting Started](#getting-started)
- [Input Parameters](#input-parameters)
- [Outputs](#outputs)
- [Example](#example)
- [Notation](#notation)
- [Assumptions](#assumptions)
- [Limitations](#limitations)
- [Purpose](#purpose)
- [References](#references)
- [License](#license)
- [Author](#author)

## Overview

This repository contains a MATLAB application that integrates four programmes, developed to investigate progressively the aeroelastic behaviour of straight and swept wings.

The analysis starts from a standard 2-DOF straight-wing model, with heave and pitch as the two degrees of freedom. The model is then extended to swept-wing configurations over a range of sweep angles, covering backward-swept, unswept and forward-swept wings. Subsequent stages introduce flutter and divergence analyses and an additional degree of freedom, defined by a second assumed bending shape, which extends the formulation to a 3-DOF model.

## Repository Structure

The application brings together the following four analysis stages.

### 1. 2-DOF straight-wing model (`prog.m`)

Baseline bending–torsion model with two degrees of freedom:
- **Heave** (bending displacement), described by one assumed bending shape;
- **Pitch** (torsional rotation), described by one assumed torsional shape.

The aeroelastic behaviour is evaluated over a range of airspeeds by tracking the damping ratio and the linear frequency of each mode. Divergence and flutter speeds are not part of this stage.

### 2. 2-DOF swept-wing model (`prog2.m`)

Extension of the baseline formulation to swept wings, accounting for the effect of the sweep angle on the aeroelastic system. As a consistency check, setting the sweep angle to zero recovers the response of the straight-wing model.

### 3. Swept-wing flutter and divergence analysis (`prog3.m`)

Stability analysis of the swept-wing model, determining the critical flutter and divergence speeds as functions of the sweep angle.

### 4. Swept-wing model with an additional degree of freedom (`prog4.m`)

Extension of the formulation to a third degree of freedom, introduced through a second assumed bending shape. The generalised system matrices are obtained with the Rayleigh–Ritz method.

**Other files:**
- `app_aeroelastic.m`: graphical application that combines the three models (straight 2-DOF, swept 2-DOF, swept 3-DOF) and produces the plots and exported files.

## Main Features

- Progressive development from straight-wing to swept-wing configurations
- Aeroelastic modelling based on bending–torsion coupling
- Analysis of forward-swept and backward-swept configurations
- Evaluation of damping ratio and linear frequency trends with airspeed
- Determination of flutter and divergence speeds
- Extension of the 2-DOF formulation to a 3-DOF model
- MATLAB implementation with visualisation of results

## Requirements

- MATLAB R2024b or later
- No Toolboxes required

## Getting Started

1. Download or clone the repository.
2. Open MATLAB and navigate to the repository folder.
3. Type `app_aeroelastic` in the Command Window.
4. Select the model: straight wing 2-DOF, swept wing 2-DOF or swept wing 3-DOF.
5. Set the input parameters (see [Input Parameters](#input-parameters)) and press **Compute**.

## Input Parameters

Inputs set in the application:

| Parameter | Symbol | Unit | Default | Description |
|---|---|---|---|---|
| Registration number | – | – | 2211346 | Last three digits set the structural parameters (see below) |
| Model | – | – | Swept 2-DOF | Straight 2-DOF, swept 2-DOF or swept 3-DOF |
| Maximum speed | V_max | m/s | 500 | Upper limit of the speed range |
| Speed step | ΔV | m/s | 0.2 | Speed increment |
| Sweep angle | Λ | deg | 0 | From −30° to +30° in 5° steps; used for the V-f and V-g plots (disabled for the straight-wing model) |
| Speed for table | V | m/s | 100 | Speed at which the frequency and damping table is shown |

Fixed parameters:

| Parameter | Symbol | Value | Description |
|---|---|---|---|
| Projected semi-span | s | 7.5 m | Span used for aerodynamic integration |
| Chord | c | 2 m | Constant chord |
| Mass per unit span | m | 100 kg/m | Structural mass |
| Air density | ρ | 1.225 kg/m³ | Standard sea-level value |
| Lift-curve slope | a | 2π | Two-dimensional thin-airfoil value |
| Unsteady pitch-rate term | M_θ̇ | −1.2 | Held constant |
| Structural damping ratio | ζ | 1 % | Rayleigh damping, same for both modes |

Parameters set by the registration number, with d1, d2, d3 the last, second-last and third-last digits:
- Elastic-axis position: x_f = (0.400 + 0.015·d1)·c
- Bending stiffness: EI = (0.75 + 0.06·d3)·6.0×10⁷
- Torsional stiffness: GJ = (0.75 + 0.06·d2)·2.0×10⁶

## Outputs

The application shows the results in the window:

- **Critical speeds tab:** divergence and flutter speeds against sweep angle (not available for the straight-wing model).
- **V-f and V-g tab:**
  - frequency against airspeed for each mode at the selected sweep angle;
  - damping ratio against airspeed for each mode, with the divergence speed (dashed line) and the flutter point (circle) marked when present.
- **Tables:** divergence and flutter speeds for all sweep angles, and frequencies and damping ratios of all modes at the speed chosen in the input.

**Export** saves the following files in the working folder:
- `results.txt`: divergence and flutter speeds against sweep angle (header only for the straight-wing model);
- `freq_damp.txt`: frequencies and damping ratios of all modes against speed, at the selected sweep angle;
- `critical_speeds.png`, `freq_vs_speed.png`, `damping_vs_speed.png`: the three plots, at 300 dpi.

## Example

Reference case: registration number 2211346 (d1 = 6, d2 = 4, d3 = 3), swept 2-DOF model, sweep angle 0°.

Expected divergence speed from the analytical formula (eq. 7.45): about 169 m/s. The application should give a value close to this at Λ = 0.

## Notation

| Symbol | Meaning |
|---|---|
| *h* | Heave (bending) displacement |
| *θ* | Pitch (torsional) rotation |
| *V* | Airspeed |
| *ζ* | Damping ratio |
| *f* | Linear frequency |
| Λ | Sweep angle |
| *s* | Projected (aerodynamic) span, 7.5 m |
| *s*₀ | Structural span, *s* / cos Λ |
| *c* | Chord |
| *a* | Lift-curve slope |
| *x_A* | Distance between the elastic axis and the aerodynamic centre |
| *x_f* | Elastic-axis position from the leading edge |
| *EI*, *GJ* | Bending and torsional stiffness |
| *m* | Mass per unit span |
| M_θ̇ | Unsteady pitch-rate term, held at −1.2 |

## Assumptions

- **Strip theory:** aerodynamic loads are computed per unit span.
- **Span definitions:** aerodynamic integrals are taken over the projected span *s*; the structural model uses the structural span *s*₀ = *s* / cos Λ.
- **Aerodynamic damping, straight wing:** the unswept aerodynamic damping from the reference text (eq. 10.14).
- **Aerodynamic damping, swept wing:** the sweep-dependent damping used for the swept models is an extension of this work. It is not taken from the reference text, and it is not verified against experiments.
- **Wake effects:** M_θ̇ = −1.2 is held constant, so wake effects are neglected.
- **Structural damping:** 1 % in both modes (Rayleigh damping).
- **Divergence:** first airspeed at which the stiffness determinant changes sign.
- **Flutter:** first airspeed at which an oscillatory mode (frequency above 0.1 Hz) reaches zero damping, accepted only below the divergence speed.

## Limitations

- Linear aeroelastic model: results are not valid for large amplitudes or nonlinear flutter.
- Strip theory neglects three-dimensional aerodynamic effects along the span.
- Only the modes described in the Repository Structure section are included; other modes are not modelled.
- The swept-wing damping term is an extension of this work. Flutter results with sweep should be read with this in mind.
- Results were checked analytically for the divergence speed at Λ = 0; the full application has not been validated against experimental data.

## Purpose

The application provides a unified framework for studying how wing sweep and model complexity affect aeroelastic stability, and for comparing results across the different modelling stages.

## References

- J. R. Wright, J. E. Cooper, *Introduction to Aircraft Aeroelasticity and Loads*, 2nd ed., Wiley, 2015. Equations used: 7.42 (aerodynamic integration), 7.44 (swept aerodynamic stiffness), 7.45 (divergence dynamic pressure), 10.8 (inertia matrix), 10.9 (stiffness matrix), 10.14 (unswept aerodynamic damping).
- F. Scabbia, course lectures in Structural Dynamics and Aeroelasticity, University of Padova, 2026.

## License

The code is for coursework use only.

---

<sub>Developed as part of the *Structural Dynamics and Aeroelasticity* course, Master's Degree in Aerospace Engineering, University of Padova.</sub>
