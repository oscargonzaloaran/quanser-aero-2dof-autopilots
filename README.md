# Autopilots for a 2-DOF helicopter (Quanser Aero): classical control vs LQR

Pitch and yaw control of a **Quanser Aero** platform configured as a 2-DOF helicopter. The controllers were designed in MATLAB/Simulink and then tested on the real hardware.

Coursework for *Control and Guidance* (MatLab tutorial 5, "Autopilots"), Grado en Ingeniería de Sistemas Aeroespaciales, EETAC – UPC.
**Authors:** Oscar Gonzalo Aran · Adam Ruiz Herrero

<p align="center">
  <img src="media/quanser_aero_lab_test.gif" width="560" alt="Quanser Aero running in the lab">
  <br><em>Early test on the real platform (full video: <a href="media/quanser_aero_lab_test.mp4">media/quanser_aero_lab_test.mp4</a>)</em>
</p>

## The problem

The plant is a **2×2 MIMO system**. Each rotor voltage moves both angles:

$$
\begin{cases}
J_p\ddot\theta + D_p\dot\theta + K_{sp}\theta = K_{pp}V_p + K_{py}V_y\\
J_y\ddot\psi + D_y\dot\psi = K_{yy}V_y + K_{yp}V_p
\end{cases}
$$

What makes this plant hard to control:

- **The cross-coupling is stronger than the direct effect.** $K_{py}=0.0021$ is almost twice $K_{pp}=0.0011$, and $|K_{yp}|=0.0027 > K_{yy}=0.0022$.
- **Pitch is lightly damped** ($\xi = 0.12$), and **yaw is a pure integrator**.
- Closing one loop multiplies the gain the other loop sees by **≈3.3**.

**Specifications:** $e_{ss} \le 2^\circ$, $t_p \le 2$ s, $PO \le 7.5\%$, $|V_p|,|V_y| \le 24$ V.
**References:** square waves, ±10° in pitch and ±45° in yaw.

## What we did

| # | Design | Idea |
|---|--------|------|
| 1 | Classical pair (Q5–Q6) | Pitch: complex zeros on the plant poles plus a lag. Yaw: lead. Each one tuned on its own direct transfer function (G11, G22). |
| 2 | Retuned classical pair | Lower gains so that the *coupled* linear model is stable. |
| 3 | Robust classical pair (redesigned in the lab) | Pitch: PID with a filtered derivative. Yaw: lead. Tuned to keep ξ ≥ 0.2 over a family of 97 plausible plants identified from tests 1 and 2. |
| 4 | **LQR** (Bryson's rule) | Full 2×4 state feedback $u = K(X_d - X)$, so the coupling is part of the design. No pre-filter needed. |

```matlab
K = [36.97 -15.81 18.36 -8.89;
     67.73   9.29 29.69  5.04];   % theta_max = 15 deg, psi_max = 75 deg, V_max = 24 V
```

## Results on the real platform

| Real test | Pair 1 | Pair 2 | Pair 3 (robust) | **LQR** |
|---|---|---|---|---|
| Result | unstable, stopped at 5.3 s | ±20° limit cycle | stable | **stable at the first attempt** |
| Pitch $e_{ss}$ | – | – | 2.1–4.9° | 1.6–5.2° |
| Pitch $t_p$ | – | – | > 2 s | **1.2–1.3 s** |
| Yaw $e_{ss}$ | – | doesn't follow | 12–15° | 0.7–6° |
| $V_p$ saturated | 38 % | 10 % | 2.3 % | **0.8 %** |

**Key takeaways**

- Two independent SISO controllers that each look great alone can be **unstable together**. The coupled model predicted poles at $+0.36 \pm 3.02i$, and the real platform oscillated at that same frequency.
- A design that is only stable for the nominal model is not enough. Pair 2 became a limit cycle on the real platform because of unmodelled motor lag and gain mismatch.
- The **LQR** handles the coupling naturally. It worked at the first attempt, was fast, and barely saturated.
- The remaining steady-state error comes from a real pitch gain that is ~2.5× smaller than the model's and from rotor asymmetry. The next step would be an **LQR with integral states**.

### Simulation (complete coupled model)

| Classical pair, coupled model | LQR, coupled model |
|---|---|
| ![](figures/simulation/sim_classical_coupled.png) | ![](figures/simulation/sim_lqr_coupled.png) |

### Lab scopes (blue: measured, yellow: reference / voltage)

| Test 1 – classical (unstable) | Test 2 – retuned (limit cycle) |
|---|---|
| ![](figures/lab/test1_classical_unstable.png) | ![](figures/lab/test2_classical_retuned_limit_cycle.png) |
| **Test 3 – robust classical** | **LQR** |
| ![](figures/lab/test3_classical_robust.png) | ![](figures/lab/test4_lqr.png) |

The full analysis, with every question, derivation, table and figure, is in the **[report (PDF)](report/M5_Autopilots_report.pdf)**.

## Repository structure

```
├── matlab/M5_autopilots.m     # full analysis: TFs, classical design, robust redesign, state space, LQR, Simulink runs, figures
├── models/                    # put the course Simulink models here (not included)
├── report/                    # final report (PDF)
├── figures/
│   ├── simulation/            # Simulink results (decoupled, coupled, retuned, robust, LQR)
│   ├── lab/                   # scope captures from the real platform
│   └── simulink/              # block diagrams
└── media/                     # video of the platform in the lab
```

## How to run

1. MATLAB with **Control System Toolbox** and **Simulink**.
2. Copy the course models `s_aero_2dof_TClass_control.slx` and `s_aero_2dof_Tlqr_control.slx` into `models/`. They are provided by the course and are not redistributed here.
3. Run `matlab/M5_autopilots.m`. It prints the step metrics for every design and exports the figures as PDFs next to the script.

The controller design and analysis sections (transfer functions, margins, root locus, state space, `lqr`) run without the Simulink models.

## License

The MATLAB code is released under the [MIT License](LICENSE). The report, figures and video are © the authors.
