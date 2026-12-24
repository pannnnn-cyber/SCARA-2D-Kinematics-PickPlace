# 2D SCARA Pick-and-Place Robot — Forward-Kinematics Solver & Motion Simulator

![Python](https://img.shields.io/badge/Python-3.10%2B-blue?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-Matrix%20Kinematics-013243?logo=numpy)
![Matplotlib](https://img.shields.io/badge/Matplotlib-2D%20Animation-11557c)
![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)
[![CI](https://github.com/pannnnn-cyber/SCARA-2D-Kinematics-PickPlace/actions/workflows/ci.yml/badge.svg)](https://github.com/pannnnn-cyber/SCARA-2D-Kinematics-PickPlace/actions/workflows/ci.yml)

A Python robotics engineering project implementing a **2D two-link planar SCARA pick-and-place manipulator** using strict chained $3 \times 3$ homogeneous transformation matrices, workspace boundary safety checks, a two-stage coarse-to-fine forward-kinematics (FK) grid solver, minimum-travel elbow continuity selection, and real-time 2D Matplotlib trajectory animation.

- **Demo Video (<= 3 min):** [Watch full 4-case demonstration on Google Drive](https://drive.google.com/file/d/1TIFG-HRp63pmmXO58k6Dwn7VKZCS1UmD/view?usp=sharing)
- **Technical Report (PDF):** [Read 6-page Engineering Report (`docs/Technical_Report.pdf`)](docs/Technical_Report.pdf)

---

## Engineering Highlights

| Capability | Implementation & Verified Result |
|---|---|
| **Matrix-Chain Forward Kinematics** | Strictly chains $3 \times 3$ homogeneous matrices (`T_base @ T_j1 @ T_j2 @ T_end`) without expanded trigonometric shortcuts. |
| **Workspace Safety Enforcement** | Pre-validates both Pick and Place coordinates against the annular workspace $r \in [80\text{ mm}, 520\text{ mm}]$, cleanly rejecting out-of-reach and inner dead-zone targets before planning. |
| **Two-Stage Coarse-to-Fine FK Solver** | Reduces search cost from **12.97M** evaluations (global $0.1^\circ$ grid) to **36,123** evaluations (**>350x speedup**, ~1 s runtime) while achieving **0.178–0.231 mm** positioning accuracy (well under the `1.0 mm` spec). |
| **Elbow Continuity Optimization** | Minimizes total joint travel $|\Delta\theta_1| + |\Delta\theta_2|$ across Elbow-Right ($\theta_2 \ge 0^\circ$) and Elbow-Left ($\theta_2 < 0^\circ$) branches — cutting joint motion by **96.4%** (`12.4°` vs. `343.5°`) on closely spaced targets with zero $180^\circ$ elbow flips. |
| **Interactive 2D Simulation & Tests** | `N = 100`-step joint-space interpolation with live pose overlay, wrist path trail, and automated `unittest` verification across all four benchmark scenarios. |

---

## Robot Geometry & Kinematic Formulation

- **Link Lengths:** Upper arm $L_1 = 300.0\text{ mm}$, Forearm $L_2 = 220.0\text{ mm}$
- **Base Frame & Home Pose:** $(x_{\text{base}}, y_{\text{base}}, \theta_{\text{base}}) = (0, 0, 0^\circ)$, Home $(\theta_1, \theta_2) = (0^\circ, 0^\circ)$
- **Reachable Annulus:** $R_{\min} = |L_1 - L_2| = 80.0\text{ mm}$ to $R_{\max} = L_1 + L_2 = 520.0\text{ mm}$

Each planar rigid transformation is represented as a $3 \times 3$ homogeneous matrix:

$$T(\theta, dx, dy) = \begin{bmatrix} \cos\theta & -\sin\theta & dx \\ \sin\theta & \cos\theta & dy \\ 0 & 0 & 1 \end{bmatrix}$$

Elbow and wrist world poses are computed purely via chained matrix multiplication:

$$T_{\text{elbow}} = T_{\text{base}} \cdot T(\theta_1, 0, 0) \cdot T(0, L_1, 0)$$

$$T_{\text{wrist}} = T_{\text{base}} \cdot T(\theta_1, 0, 0) \cdot T(\theta_2, L_1, 0) \cdot T(0, L_2, 0)$$

<p align="center">
  <img src="assets/fig_kinematics.png" alt="2D SCARA Kinematic Geometry and Reachable Workspace" width="520">
</p>

### Two-Stage FK Sweep & Elbow Continuity
1. **Stage 1 (Coarse Sweep, $2^\circ$ steps):** Scans $\theta_1, \theta_2 \in [-180^\circ, 180^\circ]$ (`32,761` points), recording the lowest-error wrist candidate separately for **Elbow-Right** ($\theta_2 \ge 0^\circ$) and **Elbow-Left** ($\theta_2 < 0^\circ$).
2. **Stage 2 (Fine Sweep, $0.1^\circ$ steps):** Refines each coarse optimum within $\pm 2.0^\circ$ (`1,681` points per posture) while clamping to $[-180^\circ, 180^\circ]$ and preserving branch sign to prevent crossover near $\theta_2 = 0^\circ$.
3. **Continuity Selection:** Selects the valid posture minimizing total joint travel relative to the current configuration:

$$\text{Travel} = |\theta_1 - \theta_{1,\text{curr}}| + |\theta_2 - \theta_{2,\text{curr}}|$$

---

## Verification Results (4 Benchmark Cases)

| Test Case | Targets (mm) | Radial Distance $r$ | Selected Posture | Joint Angles $(\theta_1, \theta_2)$ | Achieved Wrist (mm) | Positioning Error | Outcome |
|---|---|---|---|---|---|---|---|
| **Case 1 (Nominal)** | Pick `(350, -150)`<br>Place `(-200, 300)` | `380.79 mm`<br>`360.56 mm` | Elbow-Left<br>Elbow-Left | `(12.0°, -87.1°)`<br>`(161.2°, -93.6°)` | `(350.01, -150.23)`<br>`(-200.16, 300.08)` | `0.230 mm`<br>`0.178 mm` | **PASS** (`< 1.0 mm`) |
| **Case 2 (Too Far)** | Pick `(450, 400)`<br>Place `(200, 200)` | `602.08 mm` (`> 520`) | — | Halted at Step 3 | — | — | **PASS** (`Target Too Far`) |
| **Case 3 (Dead-Zone)** | Pick `(30, 40)`<br>Place `(250, 100)` | `50.00 mm` (`< 80`) | — | Halted at Step 3 | — | — | **PASS** (`Inner Dead-Zone`) |
| **Case 4 (Continuity)** | Pick `(250, 100)`<br>Place `(220, 140)` | `269.26 mm`<br>`260.77 mm` | Elbow-Right<br>Elbow-Right | `(-23.3°, 120.0°)`<br>`(-13.1°, 122.2°)` | `(249.87, 99.83)`<br>`(220.20, 139.89)` | `0.213 mm`<br>`0.231 mm` | **PASS** (`12.4°` vs. `343.5°`) |

### Case 1 — Nominal Pick-and-Place Transfer
<p align="center">
  <img src="assets/fig_case_1.png" alt="Case 1 Nominal Pick and Place Simulation" width="840">
</p>

### Case 4 — Elbow Continuity (Zero 180° Flip)
<p align="center">
  <img src="assets/fig_case_4.png" alt="Case 4 Elbow Continuity Simulation" width="840">
</p>

---

## Quick Start

### 1. Install Dependencies
```bash
pip install -r requirements.txt
```

### 2. Run Interactive 2D Simulation
Edit the top-level `pick_xy` and `place_xy` coordinates at the top of `scara_pick_place.py` (Cases 1–4 are pre-configured) and run:
```bash
python scara_pick_place.py
```

### 3. Run Automated Verification Tests
```bash
python -m unittest -v test_kinematics.py
```

---

## Project Structure

```text
SCARA-2D-Kinematics-PickPlace/
├── .github/workflows/ci.yml   # Automated GitHub Actions verification pipeline
├── assets/                    # Verified simulation snapshots & kinematic schematic
│   ├── fig_kinematics.png
│   ├── fig_case_1.png
│   └── fig_case_4.png
├── docs/
│   └── Technical_Report.pdf   # 6-page engineering report (formulation, results, figures)
├── scara_pick_place.py        # Core 3x3 FK solver, workspace guard, continuity selector & 2D animator
├── test_kinematics.py         # Unit & benchmark verification suite (Cases 1–4)
├── requirements.txt           # Python dependencies (numpy, matplotlib)
├── LICENSE                    # MIT License
└── README.md
```

---

## Skills Demonstrated
- **Robotics & Kinematics:** 2D homogeneous transformation matrices ($SE(2)$), forward kinematics chaining, workspace boundary modeling, kinematic branch selection, and joint-space trajectory interpolation.
- **Numerical Optimization & Algorithms:** Hierarchical coarse-to-fine grid search design balancing positioning precision (`< 0.25 mm`) against runtime efficiency (`> 350x` speedup over naive fine search).
- **Software Engineering & Verification:** Modular Python architecture, automated `unittest` regression testing, CI workflow integration with GitHub Actions, and clear engineering visualization with NumPy and Matplotlib.

## Author
**Pan Ziheng** — B.Sc. Computer Science / Robotic System Development  
Developed collaboratively with Sheng Jiawei for *CCS4702-1: Robotic System Development*.
