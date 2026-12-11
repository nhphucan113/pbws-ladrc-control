# Active Disturbance Rejection Control (LADRC) for a Partial Body Weight Support (PBWS) System

MATLAB/Simulink modeling, controller design, and frequency-domain stability analysis of **Linear Active Disturbance Rejection Control (LADRC)** for a **Partial Body Weight Support (PBWS)** gait-rehabilitation system — developed at **Motion Control and Applied Robotics Laboratory (WSR Lab)**, School of Electrical and Electronic Engineering (SEEE), **Hanoi University of Science and Technology (HUST)**.

---

## Overview

A Partial Body Weight Support (PBWS) winch system must maintain a constant assistive unloading force (e.g., `155 N`, ~20% body weight for a `79 kg` subject) while rejecting periodic gait-induced vertical disturbances and actuator-harness dynamics.

This repository compares **three progressive control architectures** from a 5th-order patient model to a full 8th-order coupled motor–patient plant:

| Module | Plant Model | Controller & Observer | Key Features |
|---|---|---|---|
| **`01_5th_order_ladrc/`** | 5th-order 2-mass biomechanical patient–harness model (`m1 = 26.6 kg`, `m2 = 52.4 kg`) | **5th-order LADRC** + 6th-order LESO (`wcl = 18`, `k_eso = 10`, `b0 = 316`) | Baseline full-order state-space disturbance rejection against periodic gait harmonics |
| **`02_8th_order_full_ladrc/`** | 8th-order coupled motor (3rd-order) + patient (5th-order) plant | **8th-order LADRC** + 9th-order LESO (parameterized by `wcl`, `k`) | Full-order benchmark highlighting high-order observer tuning sensitivity |
| **`03_8th_order_reduced_ladrc/`** *(Recommended)* | **8th-order coupled motor + patient state-space plant** (`A, B, C, P`) | **Reduced-Order 2nd-order LADRC** + 3rd-order LESO (`wc = 550`, `keso = 30`, `b0 = 4.812e7`) | **Linear Tracking Differentiator (LTD, `R = 40`)** + frequency-domain **Bode / Phase Margin** stability verification (`margin(Gol)`) |

---

## Simulink Model Architectures

### 1. Reduced-Order 2nd-Order LADRC + LTD on the 8th-Order Coupled PBWS Plant
![8th-Order Plant with Reduced 2nd-Order LADRC](assets/simulink_8th_order_reduced_ladrc.png)

### 2. Full-Order Benchmarks (5th-Order & 8th-Order LADRC)
| 5th-Order Plant + 5th-Order LADRC | 8th-Order Plant + 8th-Order LADRC |
|---|---|
| ![5th-Order LADRC](assets/simulink_5th_order_ladrc.png) | ![8th-Order Full LADRC](assets/simulink_8th_order_full_ladrc.png) |

---

## Repository Structure

```text
pbws-ladrc-control/
├── README.md
├── LICENSE
├── .gitignore
├── assets/
│   ├── simulink_5th_order_ladrc.png
│   ├── simulink_8th_order_full_ladrc.png
│   └── simulink_8th_order_reduced_ladrc.png
├── 01_5th_order_ladrc/
│   ├── SolieuADRC.m                    # 5th-order patient plant + 5th-order LADRC/LESO matrices
│   └── plantbac5.slx                   # Simulink closed-loop model
├── 02_8th_order_full_ladrc/
│   ├── init_full_order_ladrc.m         # Parameter initialization (wcl, k)
│   └── pbws_8th_order_full_ladrc.slx   # 8th-order plant + 8th-order LADRC Simulink model
└── 03_8th_order_reduced_ladrc/
    ├── Code2010.m                      # 8th-order coupled plant + 2nd-order LADRC + LTD + Bode/PM script
    └── plantbac8.slx                   # Simulink closed-loop model with reduced-order LADRC & LTD
```

---

## Quick Start (MATLAB / Simulink)

### Recommended: 2nd-Order Reduced-Order LADRC on 8th-Order Plant + Bode Analysis
```matlab
cd 03_8th_order_reduced_ladrc
run('Code2010.m')       % Loads 8th-order plant (A,B,C,P), 2nd-order LADRC + LTD, and plots Bode Phase Margin
open_system('plantbac8.slx')
```

### 5th-Order Baseline LADRC
```matlab
cd 01_5th_order_ladrc
run('SolieuADRC.m')
open_system('plantbac5.slx')
```

### 8th-Order Full-Order LADRC Benchmark
```matlab
cd 02_8th_order_full_ladrc
run('init_full_order_ladrc.m')
open_system('pbws_8th_order_full_ladrc.slx')
```

---

## Requirements
- MATLAB R2023b / R2024b (or compatible)
- Simulink & Control System Toolbox

---

## Author & License
- **Author:** Nguyen Huu Phuc An — Undergraduate Research Member, **WSR Lab**, School of Electrical and Electronic Engineering (SEEE), HUST.
- Released under the [MIT License](LICENSE).
