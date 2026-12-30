# ROBOT-M1: 3-DOF Articulated Robotic Manipulator Simulation

Kinematics modeling, cubic trajectory planning, and 3D autonomous pick-and-place simulation of a 3-DOF articulated robotic manipulator (`ROBOT-M1`), developed during the **Def-Space Autumn Internship Programme 2026** organized by the **Bharat Space Education Research Centre (BSERC)**.

## Simulation Demo

https://github.com/user-attachments/assets/f9577139-dd41-48e0-a4dd-6068b4b45a04

## Key Features
- **Zero-Toolbox MATLAB Implementation:** Runs in standard MATLAB without external robotics toolboxes (`run_robot_m1.m`).
- **URDF Robot Description:** Complete 3-DOF manipulator geometry, revolute joint limits, and link dimensions defined in `robbot_3dof.urdf` ($d_1 = 0.30\text{ m}$, $a_2 = 0.40\text{ m}$, $a_3 = 0.35\text{ m}$).
- **Analytical Kinematics & Verification:** Standard Denavit–Hartenberg (D-H) forward kinematics paired with closed-form elbow-up inverse kinematics verified to $< 1\text{ mm}$ end-effector error across 8 pick-and-place waypoints.
- **Smooth Trajectory Planning:** Cubic polynomial joint trajectory interpolation with zero-velocity boundary conditions over a $12.5\text{ s}$ pick-and-place cycle, plotting joint positions, velocities, and accelerations.
- **3D Pick-and-Place Animation:** Real-time 3D kinematic visualization tracking end-effector path and object transfer.

## Manipulator Parameters
| Link / Joint | Parameter | Value | Description |
| :--- | :---: | :---: | :--- |
| **Base (`joint1`)** | $d_1$ | $0.30\text{ m}$ | Base yaw rotation around Z-axis ($[-\pi, \pi]$) |
| **Upper Arm (`joint2`)** | $a_2$ | $0.40\text{ m}$ | Shoulder pitch around -Y-axis ($[-\pi/2, 3\pi/4]$) |
| **Forearm (`joint3`)** | $a_3$ | $0.35\text{ m}$ | Elbow pitch around -Y-axis ($[-5\pi/6, 5\pi/6]$) |

## Repository Contents
- `run_robot_m1.m` — Main MATLAB simulation script (analytical IK solver, D-H FK verification, cubic trajectory generator, trajectory plots, and 3D pick-and-place animation).
- `robbot_3dof.urdf` — URDF XML model defining base, shoulder, upper arm, forearm, and end-effector frames.
- `*.pdf` — Technical project report and methodology documentation.

## How to Run
1. Clone or download this repository and open MATLAB.
2. Navigate to the repository directory and run:
   ```matlab
   run_robot_m1
