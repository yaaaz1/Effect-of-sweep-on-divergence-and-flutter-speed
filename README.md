# Effect-of-sweep-on-divergence-and-flutter-speed

## Overview
This repository contains a MATLAB application integrating four programmes developed to progressively investigate the aeroelastic behaviour of straight and swept-wing configurations.

The analysis begins with a standard 2-DOF straight-wing model, in which heave and pitch represent the two degrees of freedom. The model is then extended to swept-wing configurations over a range of sweep angles, covering backward-swept, unswept and forward-swept wings. Further developments incorporate flutter and divergence analyses, followed by the introduction of an additional degree of freedom through a second assumed bending shape, thus extending the formulation to a 3-DOF model.

## Repository Structure

The MATLAB application brings together the following four analysis stages:

### 1. 2-DOF straight-wing model (`prog.m`)
Development of the standard 2-DOF straight-wing model, considering two degrees of freedom: 
- Heave (bending displacement): represented by one assumed bending shape;
- Pitch (torsional rotation): represented by one assumed torsional shape.

The aeroelastic behaviour is then analysed across a range of airspeeds by tracking the corresponding changes in damping ratio and linear frequency.

### 2. 2-DOF swept-wing model (`prog2.m`)
Extension of the baseline formulation to swept-wing configurations, accounting for the effects of the sweep angle on the aeroelastic system. 
The programme is checked by setting the sweep angle to zero and verifying that the resulting aeroelastic response matches that of the baseline straight-wing model.

### 3. Swept-wing flutter and divergence analysis (`prog3.m`)
Extension of the swept-wing model to investigate aeroelastic stability and determine the critical flutter and divergence velocities as a function of the sweep angle.

### 4. Swept-wing model with an additional degree of freedom (`prog4.m`)
Further development of the aeroelastic formulation through the introduction of a third degree of freedom, using the Rayleigh–Ritz method to obtain the corresponding generalised system matrices.

## Main features

- Progressive development from a straight-wing to a swept-wing configuration;
- Aeroelastic modelling based on bending–torsion coupling;
- Investigation of forward-swept and backward-swept configurations;
- Evaluation of aeroelastic response through damping ratio and linear frequency trends with airspeed;
- Evaluation of flutter and divergence velocities;
- Extension of the original 2-DOF formulation to a 3-DOF model;
- MATLAB-based implementation and visualisation.

## Requirements

- MATLAB

## How to run

1. Download or clone the repository
2. Open MATLAB
3. Type `app_aeroelastic` in the Command Window
4. Select the model
5. Set the model parameters and run the corresponding analysis

## Assumptions

- Strip theory: aerodynamic loads are computed per unit span.
- Aerodynamic integrals are taken over the projected span s; the structural model uses the structural span s₀ = s/cos Λ.
- The straight-wing model uses the unswept aerodynamic damping of the reference book (eq. 10.14).
- M_θ̇ = −1.2 is constant, so wake effects are neglected.
- Structural damping is 1% in both modes (Rayleigh damping).
- Flutter is accepted only below the divergence speed.

## Purpose

The application provides a unified framework for studying the influence of wing sweep and model complexity on aeroelastic stability, allowing the results obtained from different modelling stages to be compared.

## References

- Jan R. Wright, Jonathan E. Cooper. *Introduction to Aircraft Aeroelasticity and Loads*, 2. ed., Wiley, 2015;
- Scabbia Francesco. *Lectures in Structural Dynamics and Aeroelasticity*, University of Padova, 2026.

## Purpose

The application provides a single framework for studying how wing sweep and model complexity affect aeroelastic stability, and for comparing the results of the different modelling stages.

---
<sub>This project was developed as part of the <i>Structural Dynamics and Aeroelasticity</i> course within the Master's Degree programme in Aerospace Engineering at the University of Padova.</sub>
