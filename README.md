# Effect of Sweep on Divergence and Flutter Speed

## Overview

This repository contains a MATLAB application that integrates four programmes, developed to investigate progressively the aeroelastic behaviour of straight and swept wings.

The analysis starts from a standard 2-DOF straight-wing model, with heave and pitch as the two degrees of freedom. The model is then extended to swept-wing configurations over a range of sweep angles, covering backward-swept, unswept and forward-swept wings. Subsequent stages introduce flutter and divergence analyses and an additional degree of freedom, defined by a second assumed bending shape, which extends the formulation to a 3-DOF model.

**Main features**
- Progressive development from straight-wing to swept-wing configurations
- Aeroelastic modelling based on bending–torsion coupling
- Analysis of forward-swept and backward-swept configurations
- Evaluation of damping ratio and linear frequency trends with airspeed
- Determination of flutter and divergence speeds
- Extension of the 2-DOF formulation to a 3-DOF model
- MATLAB implementation with visualisation of results

**Purpose:** the application provides a unified framework for studying how wing sweep and model complexity affect aeroelastic stability, and for comparing results across the different modelling stages.

## Table of Contents

* [Getting started](#getting-started)
* [Numerical methodology](#numerical-methodology)
   * [Equations of motion](#equations-of-motion)
   * [Span definitions and matrices](#span-definitions-and-matrices)
   * [Aerodynamic damping and stiffness](#aerodynamic-damping-and-stiffness)
   * [Rayleigh damping](#rayleigh-damping)
   * [Divergence and flutter criteria](#divergence-and-flutter-criteria)
   * [Eigenvalue solution](#eigenvalue-solution)
   * [Notation](#notation)
   * [Assumptions and limitations](#assumptions-and-limitations)
* [Verification and examples](#verification-and-examples)
   * [Analytical divergence check](#analytical-divergence-check)
   * [Straight and swept consistency](#straight-and-swept-consistency)
   * [Divergence trend with sweep](#divergence-trend-with-sweep)
   * [Flutter trend with sweep](#flutter-trend-with-sweep)
* [Repository structure](#repository-structure)
* [References](#references)
* [License](#license)

## Getting started

**Requirements**
- MATLAB R2024b or later
- Toolboxes: none

**How to run**
1. Download or clone the repository.
2. Open MATLAB and navigate to the repository folder.
3. Type `app_aeroelastic` in the Command Window.
4. Select the model: straight wing 2-DOF, swept wing 2-DOF or swept wing 3-DOF.
5. Set the input parameters and press **Compute**.

**Input parameters**

| Parameter | Symbol | Unit | Default | Description |
|---|---|---|---|---|
| Registration number | – | – | 2211346 | Last three digits set the structural parameters (see below) |
| Model | – | – | Swept 2-DOF | Straight 2-DOF, swept 2-DOF or swept 3-DOF |
| Maximum speed | $V_{\max}$ | m/s | 500 | Upper limit of the speed range |
| Speed step | $\Delta V$ | m/s | 0.2 | Speed increment |
| Sweep angle | $\Lambda$ | deg | 0 | From −30° to +30° in 5° steps; used for the V-f and V-g plots (disabled for the straight-wing model) |
| Speed for table | $V$ | m/s | 100 | Speed at which the frequency and damping table is shown |

**Fixed parameters**:

| Parameter | Symbol | Value | Description |
|---|---|---|---|
| Projected semi-span | $s$ | 7.5 m | Span used for aerodynamic integration |
| Chord | $c$ | 2 m | Constant chord |
| Mass per unit span | $m$ | 100 kg/m | Structural mass |
| Air density | $\rho$ | 1.225 kg/m³ | Standard sea-level value |
| Lift-curve slope | $a$ | $2\pi$ | Two-dimensional thin-airfoil value |
| Unsteady pitch-rate term | $M_{\dot\theta}$ | −1.2 | Held constant |
| Structural damping ratio | $\zeta$ | 1% | Rayleigh damping, same for both modes |

Parameters set by the registration number, with $d_1$, $d_2$, $d_3$ the last, second-last and third-last digits:

$$
x_f = (0.400 + 0.015 d_1) c \qquad
EI = (0.75 + 0.06 d_3)\cdot 6.0\times10^{7} \qquad
GJ = (0.75 + 0.06 d_2)\cdot 2.0\times10^{6}
$$

**Outputs**

The application shows the results in the window:
- **Critical speeds tab:** divergence and flutter speeds against sweep angle (not available for the straight-wing model).
- **V-f and V-g tab:** frequency and damping ratio against airspeed for each mode at the selected sweep angle, with the divergence speed (dashed line) and the flutter point (circle) marked when present.
- **Tables:** divergence and flutter speeds for all sweep angles, and frequencies and damping ratios of all modes at the speed chosen in the input.

**Export** saves the following files in the working folder:
- `results.txt`: divergence and flutter speeds against sweep angle (header only for the straight-wing model);
- `freq_damp.txt`: frequencies and damping ratios of all modes against speed, at the selected sweep angle;
- `critical_speeds.png`, `freq_vs_speed.png`, `damping_vs_speed.png`: the three plots, at 300 dpi.

## Numerical methodology

The repository contains four stages:

1. **2-DOF straight-wing model (`prog.m`):** baseline bending–torsion model with heave (one assumed bending shape) and pitch (one assumed torsional shape). Damping and frequency are evaluated against airspeed; divergence and flutter are not part of this stage.
2. **2-DOF swept-wing model (`prog2.m`):** extension to swept wings, accounting for the sweep angle. Setting the sweep angle to zero recovers the straight-wing response.
3. **Swept-wing flutter and divergence analysis (`prog3.m`):** determines the critical flutter and divergence speeds as functions of the sweep angle.
4. **Swept-wing model with a third degree of freedom (`prog4.m`):** a second assumed bending shape gives a 3-DOF model; the generalised matrices are obtained with the Rayleigh–Ritz method.

The graphical application `app_aeroelastic.m` combines the three models (straight 2-DOF, swept 2-DOF, swept 3-DOF).

### Equations of motion

The equations of motion are

$$
\mathbf{A} \ddot{\mathbf{q}} + \mathbf{C} \dot{\mathbf{q}} + \mathbf{K} \mathbf{q} = \mathbf{0},
\qquad
\mathbf{C} = \mathbf{C}_{\text{aero}} + \alpha \mathbf{A} + \beta \mathbf{E},
\qquad
\mathbf{K} = \mathbf{K}_{\text{aero}} + \mathbf{E}
$$

where $\mathbf{q}$ collects the generalised coordinates (heave and pitch for the 2-DOF models).

### Span definitions and matrices

$$
s_0 = \frac{s}{\cos\Lambda}, \qquad
a_X = \frac{x_A \sin\Lambda}{s_0}
$$

Here $x_A$ is the distance between the elastic axis and the aerodynamic centre. Structural matrices for the 2-DOF models, on the structural span $s_0$:

$$
\mathbf{A} = m \cdot
\begin{bmatrix}
\dfrac{s_0 c}{5} & \dfrac{s_0}{4}\left(\dfrac{c^2}{2} - c x_f\right) \\
\dfrac{s_0}{4}\left(\dfrac{c^2}{2} - c x_f\right) & \dfrac{s_0}{3}\left(\dfrac{c^3}{3} - c^2 x_f + x_f^2 c\right)
\end{bmatrix},
\qquad
\mathbf{E} =
\begin{bmatrix}
\dfrac{4EI}{s_0^3} & 0 \\
0 & \dfrac{GJ}{s_0}
\end{bmatrix}
$$

### Aerodynamic damping and stiffness

Aerodynamic damping for the 2-DOF models, with $p = \rho V$:

$$
\mathbf{C}_{\text{aero}} =
\begin{bmatrix}
\dfrac{1}{2} p c a s\left(\dfrac{1}{5} - \dfrac{a_X}{2} + \dfrac{a_X^2}{3}\right) & 0 \\
-\dfrac{1}{2} p c a s x_A\cos\Lambda\left(\dfrac{1}{4} - \dfrac{a_X}{3}\right) & -\dfrac{p c^3 s M_{\dot\theta}}{24}
\end{bmatrix}
$$

At $\Lambda = 0$ this reduces to the unswept form (eq. 10.14 of the reference book).

Aerodynamic stiffness, with $q = \tfrac{1}{2}\rho V^2$:

$$
\mathbf{K}_{\text{aero}} =
\begin{bmatrix}
2ca\cos\Lambda\sin\Lambda q\left(\dfrac{1}{4} - \dfrac{2x_A\sin\Lambda}{3s_0} + \dfrac{x_A^2\sin^2\Lambda}{2s_0^2}\right) &
ca\cos^2\Lambda q\left(\dfrac{s_0}{4} - \dfrac{2x_A\sin\Lambda}{3} + \dfrac{x_A^2\sin^2\Lambda}{2s_0}\right) \\
-2ca x_A\cos^2\Lambda\sin\Lambda q\left(\dfrac{1}{3} - \dfrac{x_A\sin\Lambda}{2s_0}\right) &
-ca x_A\cos^3\Lambda q\left(\dfrac{s_0}{3} - \dfrac{x_A\sin\Lambda}{2}\right)
\end{bmatrix}
$$

For $\Lambda = 0$ the straight-wing stiffness is

$$
\mathbf{K}_{\text{aero}} = q c a s
\begin{bmatrix}
0 & \dfrac{1}{4} \\
0 & -\dfrac{x_A}{3}
\end{bmatrix}
$$

### Rayleigh damping

For two modes with frequencies $\omega_1$, $\omega_2$ and equal damping ratio $\zeta$:

$$
\alpha = \frac{2\zeta \omega_1\omega_2}{\omega_1 + \omega_2}, \qquad
\beta = \frac{2\zeta}{\omega_1 + \omega_2}
$$

### Divergence and flutter criteria

- **Divergence:** first airspeed at which $\det\mathbf{K}$ changes sign. For the straight wing the divergence dynamic pressure is

$$
q_{\text{div}} = \frac{3 GJ}{c s^2 a x_A}, \qquad V_{\text{div}} = \sqrt{\frac{2 q_{\text{div}}}{\rho}}
$$

- **Flutter:** first airspeed at which an oscillatory mode (frequency above 0.1 Hz) reaches zero damping. It is accepted only if $V_{\text{flu}} < V_{\text{div}}$.

### Eigenvalue solution

Frequency and damping are obtained from the eigenvalues $\lambda$ of the first-order system:

$$
f = \frac{|\mathrm{Im}(\lambda)|}{2\pi}
$$
$$
\zeta_{\text{\\%}} = -100 \frac{\mathrm{Re}(\lambda)}{|\lambda|}
$$

Modes are tracked from one speed to the next by matching the nearest frequency.

### Notation

| Symbol | Meaning |
|---|---|
| $h$ | Heave (bending) displacement |
| $\theta$ | Pitch (torsional) rotation |
| $V$ | Airspeed |
| $\zeta$ | Damping ratio |
| $f$ | Linear frequency |
| $\Lambda$ | Sweep angle |
| $s$ | Projected (aerodynamic) span, 7.5 m |
| $s_0$ | Structural span, $s/\cos\Lambda$ |
| $c$ | Chord |
| $a$ | Lift-curve slope |
| $x_A$ | Distance between the elastic axis and the aerodynamic centre |
| $x_f$ | Elastic-axis position from the leading edge |
| $EI$, $GJ$ | Bending and torsional stiffness |
| $m$ | Mass per unit span |
| $M_{\dot\theta}$ | Unsteady pitch-rate term, held at −1.2 |

### Assumptions and limitations

**Assumptions**
- **Strip theory:** aerodynamic loads are computed per unit span.
- **Span definitions:** aerodynamic integrals are taken over the projected span $s$; the structural model uses $s_0 = s/\cos\Lambda$.
- **Aerodynamic damping, straight wing:** the unswept form from the reference text (eq. 10.14).
- **Aerodynamic damping, swept wing:** the sweep-dependent damping is an extension of this work. It is not taken from the reference text and is not verified against experiments.
- **Wake effects:** $M_{\dot\theta} = -1.2$ is held constant, so wake effects are neglected.
- **Structural damping:** 1% in both modes (Rayleigh damping).

**Limitations**
- Linear aeroelastic model: results are not valid for large amplitudes or nonlinear flutter.
- Strip theory neglects three-dimensional aerodynamic effects along the span.
- Only the modes of the models described above are included.
- Flutter results with sweep depend on the extension above and should be read with this in mind.

## Verification and examples

Reference case: registration number 2211346 ($d_1 = 6$, $d_2 = 4$, $d_3 = 3$).

### Analytical divergence check

At $\Lambda = 0$, the analytical divergence speed from the formula above is about $V_{\text{div}} \approx 169$ m/s. The application should give a value close to this.

### Straight and swept consistency

At $\Lambda = 0$, the straight-wing model and the swept 2-DOF model should give the same frequencies and damping ratios. 

### Divergence and flutter trends with sweep (swept 2-DOF model)

The table reports the divergence and flutter speeds of the swept 2-DOF model for each sweep angle from −30° to +30°, taken from the `results.txt` file produced by the application with that model selected. Divergence is expected to increase with backward sweep. 

| Λ | −30° | −25° | −20° | −15° | −10° | −5° | 0° | 5° | 10° | 15° | 20° | 25° | 30° |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| $V_{\text{div}}$ [m/s] | | | | | | | | | | | | | |
| $V_{\text{flu}}$ [m/s] | | | | | | | | | | | | | |

### Divergence and flutter trends with sweep (swept 3-DOF model)

The table reports the divergence and flutter speeds of the swept 3-DOF model for each sweep angle from −30° to +30°, taken from the `results.txt` file produced by the application with that model selected. 

| Λ | −30° | −25° | −20° | −15° | −10° | −5° | 0° | 5° | 10° | 15° | 20° | 25° | 30° |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| $V_{\text{div}}$ [m/s] | | | | | | | | | | | | | |
| $V_{\text{flu}}$ [m/s] | | | | | | | | | | | | | |
## Repository structure

- `app_aeroelastic.m`: graphical application combining all the programmes.
- `prog.m`: 2-DOF straight-wing model.
- `prog2.m`: 2-DOF swept-wing model.
- `prog3.m`: swept-wing flutter and divergence analysis.
- `prog4.m`: swept-wing model with a third degree of freedom.
- `README.md`: this file.

## References

- J. R. Wright, J. E. Cooper, *Introduction to Aircraft Aeroelasticity and Loads*, 2nd ed., Wiley, 2015. Equations used: 7.42 (aerodynamic integration), 7.44 (swept aerodynamic stiffness), 7.45 (divergence dynamic pressure), 10.8 (inertia matrix), 10.9 (stiffness matrix), 10.14 (unswept aerodynamic damping).
- F. Scabbia, course lectures in Structural Dynamics and Aeroelasticity, University of Padova, 2026.

## License

The code is for coursework use only.

---

<sub>Developed as part of the *Structural Dynamics and Aeroelasticity* course, Master's Degree in Aerospace Engineering, University of Padova.</sub>
