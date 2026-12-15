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

## G7: robustness (`results/g7/`)

| G7 | Status | Evidence |
|---|---|---|
| G7 Robustness | PASSED 2026-09-23 | 12 pytest: controller state-space form = implemented controller, sample by sample; loop stability; margins on a known loop; margins bracketed by closed-loop eigenvalues. Python frequency-domain analysis vs MATLAB (toolbox `sigma`, eigenvalue bisection): spectral radius 9e-9, Ms/Mt 3e-8, PM 1e-3°, GM 1e-5 dB. 120/120 grid trajectories plus the metrics table agree |

**Linear loop analysis** (loop broken at the plant input, linear servo plant; `lti_python.csv`, `sigma_ST.png`):

| Controller (design model) | Ms | PM | GM up | Delay margin | Stable up to latency |
|---|---|---|---|---|---|
| PID (4-state) | 2.56 | 26.1° | 8.5 dB (and −15.5 dB) | 57 ms | 2 samples (3 unstable) |
| LQR-diff (4-state) | 2.42 | 28.5° | 8.8 dB | 61 ms | 3 (Ms = 186: effectively marginal) |
| LQR-kf (4-state) | 2.08 | 33.5° | 8.7 dB | 97 ms | ≥ 3 (Ms 5.5) |
| LQI-kf (4-state) | 2.51 | 25.9° | 7.4 dB (and −14.0 dB) | 68 ms | 3 (Ms 20.7) |
| **LQRs-kf (6-state servo)** | **1.71** | **42.1°** | **9.9 dB** | **133 ms** | ≥ 3 (Ms 3.1) |

The ideal-angle designs lose most of their phase margin to the unmodelled 40 ms servo. Designing on
the servo-augmented model recovers it.

**Nonlinear one-at-a-time grid** (full-model truth, noisy camera, controllers at nominal design;
`robust_python.csv`). Peak ball displacement [mm] during the S-curve carriage move:

| Truth condition | PID+FF | LQR-kf+FFp | LQI-kf+FF | LQRs-kf+FFp |
|---|---|---|---|---|
| nominal | 14.0 | 5.3 | 12.8 | **2.7** |
| hollow ball (γ = 0.6) | 11.1 | 5.3 | 11.7 | **2.8** |
| servo τ = 20 / 80 / 120 ms | 8.1 / 19.9 / 40.6 | **2.0** / 13.9 / 31.8 | 8.9 / 27.2 / **FAIL (rim)** | 8.1 / **9.8 / 23.0** |
| tilt limit 8° (controllers told the 8° stop; Stage 1 fix) | 43.1 | 19.7 | 52.5 | **16.6** |
| ac error ×0.8 / ×1.2 | 18.8 / **12.9** | 13.4 / 14.0 | 20.6 / 19.2 | **11.1** / 14.3 |
| latency 1 / 2 samples | 16.3 / 17.5 | 4.9 / 5.7 | 14.7 / 19.7 | **2.7 / 2.7** |
| camera noise 2 / 4 mm | 16.9 / 20.7 | 6.4 / 8.8 | 14.4 / 18.1 | **3.8 / 7.4** |
| combined (τ 80 ms, latency 1, 2 mm noise, hollow ball, ac ×1.2) | 26.7 | 23.2 | 38.7 | **16.5** |

- 1 of 120 runs failed: LQI-kf+FF with τ = 120 ms hits the rim.
- An 8° tilt limit cannot cancel 2 m/s², which needs atan(2/9.81) = 11.5°. That is a physical
  limit, not a control failure.
- LQRs-kf is worse than LQR-kf when the real servo is *faster* than its model (20 ms). Model-based
  compensation needs the servo to be identified.
- Settling times in the noisy S1 runs are noise-limited (see G5). Terminal error: LQRs-kf is lowest
  in every condition (0.35–1.72 mm).

## Additional verification and sizing
- **Simulink block model** (`matlab/simulink/build_bbp_simulink.m`, `verify_simulink.m`): discrete
  LQR-kf state-space block, saturation, MATLAB Function plant, `ode4` at 1 ms. It matches the script
  engine to **6.9e-17 m** (position) and 2.7e-16 rad (tilt) over 6000 steps (`results/simulink_crosscheck.txt`).
- **Actuator sizing** (`python/scripts/actuator_sizing.py`, `docs/actuator_recommendation.md`): keep
  **two** gimbal actuators with at least ±15° range. A 2 m/s² S-curve move uses at most 12.3–12.9°.

| G9 | Status | Evidence |
|---|---|---|
| G9 Report and slides (simulation scope) | DONE 2026-09-23 | `report/ieee_report.pdf` (7-page IEEE paper), `report/presentation.pdf` (12 main slides plus 4 backup demo frames, about 9 min), `docs/presentation_script.md`, `docs/viva_preparation.md`, demo `report/demo_feedforward_comparison.mp4`, `docs/requirements_traceability.md`. Every table is generated from the result CSVs. G8 (hardware) is not done |


## Stage 2 verification status (2026-09-24)
Contact and friction feasibility are now enforced. **The G4, G5 and G7 tables above predate this.**
Six runs are now failures, all at t = 1 ms after a large initial command step. The Kalman-filter
designs never fail under either servo model. See `docs/verification_changelog.md` (Stage 2) and
`results/stage2/contact_study.csv`. The paper and slides are updated in Stage 4.

## Stage 3 verification status (2026-09-24)
- Clean reproduction matches Stage 2 except for the circle rows (analytic reference derivatives, D25).
- New tested option: command shaping `+SR`.
- Validity labels are in `results/stage3/validity.csv`.
- The paper and slides are regenerated in Stage 4.

## Stage 4 (2026-09-24)
The paper and slides are regenerated from the verified data. The G3–G7 tables earlier in this file
are historical. The current numbers are in `report/tables/*.tex` (generated) and
`results/*/metrics_python.csv`.
