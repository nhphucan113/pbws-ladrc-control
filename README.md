# PBWS Force Control using Reduced-Order LADRC + LTD (MATLAB/Simulink)

Design, frequency-domain stability analysis, and Simulink verification of a **2nd-order Linear Active Disturbance Rejection Controller (LADRC/ESO)** with a **Linear Tracking Differentiator (LTD)** setpoint pre-filter applied to an **8th-order Partial Body Weight Support (PBWS)** cable-driven gait-rehabilitation system.

---

## System Overview

- **Plant (`8th-order state-space`):** Coupled actuator dynamics ($k_m = 0.0381$, $\omega_{m0} = 970\text{ rad/s}$, $\omega_{m1} = 594\text{ rad/s}$, $\zeta_m = 0.2$, $m_m = 2.26$) and 2-mass human-harness biomechanical model ($m_1 = 26.6\text{ kg}$, $m_2 = 52.4\text{ kg}$, $k_h = 14.7\text{ kN/m}$, $k_b = 22.6\text{ kN/m}$, $k_l = 400.6\text{ kN/m}$, $c_h = 316\text{ Ns/m}$, $c_b = 540\text{ Ns/m}$; Subject M1 — 20% Bias in SI units).
- **Control Objective:** Track a constant **155 N** body-weight unloading force reference under periodic 3-harmonic gait-induced disturbances ($0.6\text{ Hz}$, $1.2\text{ Hz}$, $1.8\text{ Hz}$).
- **Controller (`2nd-order LADRC` + `3rd-order ESO`):**
  - Controller bandwidth: $\omega_c = 550\text{ rad/s}$
  - Observer bandwidth: $\omega_o = k_{\text{eso}}\,\omega_c = 30 \times 550 = 16\,500\text{ rad/s}$
  - Critical gain: $b_0 = 4.812 \times 10^7$
- **Setpoint Pre-Filter (`LTD`):**
  $$H_{\text{LTD}}(s) = \frac{R^2}{s^2 + 2Rs + R^2}, \quad R = 40\text{ rad/s}$$

---

## Verified Simulation & Stability Results

### Frequency-Domain Stability Margins (`Code2010.m`)

| Metric | Value | Frequency |
| :--- | :---: | :---: |
| **Gain Margin** | **18.16 dB** (`8.093`) | $\omega_{cg} = 29\,420.54\text{ rad/s}$ |
| **Phase Margin** | **68.30°** | $\omega_{cp} = 6\,217.17\text{ rad/s}$ |

![Open-Loop Bode Margin](docs/bode_margin.png)

### Time-Domain Force Tracking (`plantbac8.slx`, $0\text{–}10\text{ s}$, Reference = `155 N`)

| Configuration | Peak Force | Overshoot | Settling Time (2%) | Steady-State Range ($t \ge 1\text{ s}$) | Max \|Error\| | RMS Error |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **2nd-Order LADRC (No LTD)** | `181.07 N` | `16.82%` | `0.3555 s` | `154.56 – 155.64 N` | `0.644 N` (`0.42%`) | `0.2905 N` |
| **2nd-Order LADRC + LTD ($R=40$)** | **`164.64 N`** | **`6.22%`** | **`0.3530 s`** | `154.56 – 155.64 N` | `0.644 N` (`0.42%`) | `0.2905 N` |

Adding the LTD pre-filter cuts setpoint overshoot from **16.82% down to 6.22%** without slowing settling time or degrading closed-loop gait disturbance rejection.

![Step Response and Gait Disturbance Rejection](docs/step_response_comparison.png)

---

## Repository Structure

```text
pbws-ladrc-control/
├── Code2010.m                       # 8th-order PBWS plant, 2nd-order LADRC/ESO, LTD, and Bode margin script
├── plantbac8.slx                    # Simulink model comparing LADRC (without LTD vs. with LTD) under gait disturbance
├── docs/
│   ├── bode_margin.png              # Open-loop Bode & Phase Margin plot
│   └── step_response_comparison.png # Transient & steady-state gait disturbance rejection plot
├── LICENSE                          # MIT License
└── README.md
```

---

## How to Run

1. Open MATLAB (tested on **R2024b** with **Simulink** and **Control System Toolbox**).
2. Set the repository folder as MATLAB's Current Folder.
3. Run the initialization & frequency-analysis script:
   ```matlab
   run('Code2010.m')
   ```
4. Open and simulate the Simulink model:
   ```matlab
   open_system('plantbac8.slx')
   sim('plantbac8.slx')
   ```
   - `Scope` displays **Branch 1** (2nd-order LADRC without LTD).
   - `Scope1` displays **Branch 2** (2nd-order LADRC with LTD setpoint pre-filter).

---

## License

MIT License — see [LICENSE](LICENSE).
