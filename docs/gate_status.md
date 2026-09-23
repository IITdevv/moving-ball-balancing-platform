# Gate status

All numbers are **simulation results with provisional parameters**. None are measurements. Truth
plant: full rotating-plate rolling model with a first-order, rate-limited servo (decision D12).
Regenerate everything with `./run_all.sh`.

| Gate | Status | Evidence |
|---|---|---|
| G0 Specification | PASSED 2026-09-23 | `decision_log.md`, `model_derivation.md`, `config/parameters.json`, `test_plan.md` |
| G1 Dynamics | PASSED 2026-09-23 | Model tests in both languages: signs, limits, finite-difference linearization, ranks. The full model is checked against an independent inertial rigid-body simulation to 1e-8 m. `results/g1/crosscheck_report.txt` 14/14 exact |
| G2 Open loop | PASSED 2026-09-23 | RK4 engine checked against closed forms (1e-12) and adaptive ODE (1e-8). Rim timing, servo step and rate limit, profile continuity. `results/g2/crosscheck_report.txt` 5/5 cases ≤ 2e-16 m. Animations use only logged states, with a frame-timestamp assertion |
| G3 PID baseline | PASSED 2026-09-23 | Pole placement exact. The nonlinear small-amplitude run matches the linear discrete prediction. Decoupling and anti-windup tested. `results/g3` 6/6 trajectories plus the metrics table |
| G4 Modern control | PASSED 2026-09-23 | DARE residual and optimality, K = toolbox `dlqr`, LQI removes a constant-disturbance offset. `results/designs` 11/11. `results/g4` 18/18 plus metrics |
| G5 Estimation | PASSED 2026-09-23 | Kalman gain = toolbox `kalman`. Empirical error covariance = (I−MC)P to within 5 % over 60k steps. Convergence from a 112 mm/s initial velocity error. Dropped frame = pure prediction. `results/g5` 32/32 plus metrics |

## G2: open loop (`results/g2/summary_python.json`)
- The uncontrolled ball hits the rim at 1.388 s (2° tilt step) and at 0.92 s (level plate, S-curve move).
- Open-loop feedforward α = atan(ac/g) alone: **80 mm** drift on the S-curve and 15 mm on the
  trapezoid. The quasi-static model predicted 18 mm and 36 mm. The difference is the plate-rotation
  kick at the ball-centre height, Ω̇·r, integrated by the open-loop double integrator. Feedforward
  needs feedback (G6).

## G3/G4: noise-free camera (`results/g4/metrics_python.csv`)

| Case | PID | LQR (diff velocity) | LQI (diff velocity) |
|---|---|---|---|
| S1a–d settling / overshoot | 2.26–2.35 s / 24–25 % | **0.97–1.02 s / 0 %** | 2.27–2.40 s / 15–23 % |
| S1 tilt RMS | 2.0–2.5° | 1.7–2.1° | 3.0–3.4° (saturates 0.06–0.12 s) |
| S2 step settling | 2.07 s | **0.90 s** | 2.03 s |
| S2 circle RMSE (r = 40 mm, T = 4 s) | 2.09 mm | 1.90 mm | **1.70 mm** |
| Quasi-static vs full deviation (A1) | 1.0–4.7 mm | 0.9–3.8 mm | 1.2–7.5 mm |

The LQR poles (s ≈ −4.1 ± 2.5j) are faster than the PID design (ωn = 3), so the comparison is at
the stated weights, not at equal bandwidth.

## G5: camera noise σ = 1 mm, shared noise sequence (`results/g5/metrics_python.csv`)

| Metric | PID | LQR-diff | **LQR-kf** | LQI-kf |
|---|---|---|---|---|
| Velocity estimate RMSE, S1 | 28–29 mm/s | 27–28 mm/s | **8.4–9.5 mm/s** | 10–12 mm/s |
| S1 settling (2 mm band) | 5.16 s* | 5.16 s* | **0.75–1.01 s** | 5.18 s* |
| Terminal radial error | 0.75 mm | 0.70 mm | **0.60 mm** | 0.83 mm |
| Tilt RMS, S1 | 2.9–3.2° | 2.6–2.9° | **1.4–1.6°** | 2.2–2.5° |
| S2 circle RMSE | 2.12 mm | 1.92 mm | **1.00 mm** | 1.15 mm |
| S5a (launched ball) settling | 5.16 s* | 5.16 s* | **0.81 s** | 5.18 s* |
| S5b (dropped frames) settling / terminal | 5.87 s / 2.13 mm | 5.63 s / 1.73 mm | **0.81 s / 0.72 mm** | 5.17 s / 0.98 mm |

\* Noise-driven true-ball motion re-enters the 2 mm band late in the run. The same noise sequence is
used for every controller, so they share the exit time. The settling metric is noise-limited for
these controllers, not transient-limited.

## G6: moving carriage and feedforward (camera noise σ = 1 mm; `results/g6/metrics_python.csv`)

| G6 | Status | Evidence |
|---|---|---|
| G6 Disturbances | PASSED 2026-09-23 | 4 pytest + 1 MATLAB test (FF law, preview plumbing, KF uses the current ac, FF ordering on the full plant). `results/g6` 21/21 trajectories plus metrics. Carriage Xc, Vc and ac are continuous (S-curve) and enter the dynamics |

Peak radial ball displacement and RMSE during an out-and-back move (0.4 m, 0.5 m/s):

| Profile | PID | PID+FF | LQR-kf | LQR-kf+FF | **LQR-kf+FFp** | LQI-kf | LQI-kf+FF |
|---|---|---|---|---|---|---|---|
| S-curve, 2 m/s², 20 m/s³ | 52.1 / 18.7 mm | 14.0 / 4.4 | 40.3 / 16.3 | 14.4 / 5.1 | **5.3 / 2.0** | 43.2 / 15.3 | 12.8 / 5.3 |
| S-curve, half limits | 23.9 / 7.9 | 6.6 / 2.5 | 20.8 / 7.3 | 7.1 / 2.5 | **2.8 / 1.1** | 20.0 / 6.6 | 6.9 / 2.8 |
| Trapezoid, 2 m/s² | 54.2 / 19.8 | 13.0 / 4.1 | 41.7 / 16.5 | 13.7 / 4.8 | **4.7 / 1.6** | 44.0 / 15.6 | 13.4 / 4.9 |

- No run failed. Feedback-only PID comes closest to the rim (54 of 87.5 mm).
- Feedforward cuts the peak by a factor of about 3. Preview feedforward cuts it by 7.6–8.8×.
- Tilt saturation occurs for up to 0.72 s without feedforward. With preview feedforward it is zero.
- The quasi-static model deviates from the full model by 1.6–8.2 mm in these runs. The quasi-static
  model is **not** adequate for moving-base transients. Results use the full model.
