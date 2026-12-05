# Nonlinear Quadrotor Modeling and LQG/LQI Control

MATLAB & Simulink simulation code developed for a Bachelor's Thesis at **Università degli Studi di Perugia (UNIPG)**.

This repository implements the 6-DOF nonlinear dynamic model of a quadrotor UAV and designs a **Linear Quadratic Gaussian controller with Integral action (LQG/LQI)** — combining a continuous-time **Kalman Filter (LQE)** and an **LQI regulator** — linearized around the hovering equilibrium to achieve pose tracking ($x, y, z, \psi$) under constant wind disturbances as well as process and sensor noise.

---

## Repository Structure

| File | Description |
| :--- | :--- |
| `main.m` | One-click entry-point script that runs controller synthesis, Simulink simulation, 2D performance plots, and (optionally) the 3D animation. |
| `THESISDRONELQG.m` | Defines quadrotor physical parameters, symbolic 6-DOF nonlinear equations of motion, Jacobian linearization around hover, Kalman Filter gain (`lqe`), and LQR with integrator gain (`lqi`). |
| `THESISNONLINEARE.slx` | Closed-loop Simulink model of the nonlinear quadrotor plant with Kalman Filter, sensor/process noise, wind disturbance, and separate state/integrator LQR gain blocks. |
| `THESISNONLINEAREUNIQUEGAIN.slx` | Equivalent closed-loop Simulink model using a single unified gain block (`-K`) acting on the multiplexed estimated state and integrator vector. |
| `THESISGRAPHS.m` | Computes settling time (5% steady-state band held for 10 s), pose standard deviation, and rotor electrical/aerodynamic power consumption, generating LaTeX-formatted plots. |
| `THESIS3D.m` | Renders a 3D animated visualization of the quadrotor trajectory and attitude evolution up to steady state. |

---

## Requirements

- **MATLAB** (tested with R2024b – R2026a; compatible with R2019b+)
- **Simulink**
- **Symbolic Math Toolbox** (`syms`, `jacobian`, `subs`)
- **Control System Toolbox** (`ss`, `lqe`, `lqi`)

---

## How to Run

### Option 1 — Automatic Execution (Recommended)
1. Open MATLAB and set this folder (`bachelor-thesis-drone`) as the **Current Folder**.
2. Open `main.m` and click **Run** (or type `main` in the Command Window).
   - Set `run_3d_animation = true;` in `main.m` if you also want to launch the 3D animation.

### Option 2 — Step-by-Step Execution
1. Run `THESISDRONELQG.m` to load drone parameters and synthesize matrices `A`, `B`, `Cs`, `Cr`, `L`, and `K` in the workspace.
2. Open and run either `THESISNONLINEARE.slx` or `THESISNONLINEAREUNIQUEGAIN.slx` in Simulink (this exports `t`, `X`, and `U` to the MATLAB workspace).
3. Run `THESISGRAPHS.m` to inspect state trajectories, rotor power inputs, settling time, and consumption metrics.
4. Run `THESIS3D.m` to watch the 3D quadrotor flight animation.
