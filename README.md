
# 2D Robot Arm Simulator — Forward & Inverse Kinematics

Interactive 2-link planar robot arm simulator built with Python, NumPy and Matplotlib.


## What it does
- **Forward kinematics** — given two joint angles, computes end-effector position using 2D rotation matrices
- **Inverse kinematics** — click anywhere on screen and the arm autonomously calculates joint angles to reach that point
- Detects and flags unreachable targets outside the workspace boundary
- Motion trace shows the full path of the end-effector

## The maths
Forward kinematics using rotation matrices:
```
x = L1·cos(θ1) + L2·cos(θ1+θ2)
y = L1·sin(θ1) + L2·sin(θ1+θ2)
```
Inverse kinematics solved analytically using the cosine rule. Equations derived and verified symbolically using SymPy.

## Run it
```bash
pip install numpy matplotlib sympy
python robot_arm.py
```

## What I learned
- 2D rotation matrices and their application in robotics
- Analytical inverse kinematics derivation
- Connecting linear algebra theory to working code
- Interactive visualisation with Matplotlib widgets

## Built with
Python · NumPy · Matplotlib · SymPy
