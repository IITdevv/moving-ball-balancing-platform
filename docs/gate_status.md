# Gate status

| Gate | Status | Evidence |
|---|---|---|
| G0 Specification | PASSED 2026-09-23 | `decision_log.md`, `model_derivation.md`, `config/parameters.json`, `test_plan.md` |
| G1 Dynamics | PASSED 2026-09-23 | 14 pytest + 10 MATLAB tests; `results/g1/crosscheck_report.txt` (14/14 exact agreement) |
| G2 Open loop | PASSED 2026-09-23 | 11 pytest + 7 MATLAB G2 tests (closed forms to 1e-12, RK4 engine vs adaptive ODE to 1e-8, rim time, servo step/rate limit, profile continuity); `results/g2/crosscheck_report.txt`: 5/5 cases agree to ~1e-16 m; animations rendered only from logged states with frame-timestamp assertion |

**G2 findings (simulation, provisional parameters):**
- The uncontrolled ball reaches the rim at 1.385 s (2° tilt step) and at 0.92 s (level plate, S-curve carriage move). Both times match the physics.
- Open-loop feedforward α = atan(ac/g) alone limits drift to 18.3 mm on the S-curve move and 36.1 mm on the trapezoidal move. The residual comes from the 40 ms servo lag.
- Validity: S-curve feedforward is inside the quasi-static model's validity (RMS eps_rot 0.124 vs a 0.181 m/s² limit). Trapezoidal feedforward is **outside** it (0.43 m/s²), because acceleration steps demand near-instant tilt steps. Trapezoidal results are therefore reported as model-invalid. The S-curve is the primary moving-base profile.
| G3 PID baseline | PASSED 2026-09-23 | 9 pytest + 4 MATLAB G3 tests (pole placement exact, nonlinear small-amplitude run = linear discrete prediction, decoupling, anti-windup vs no-anti-windup); `results/g3/crosscheck_report.txt` 6/6 cases agree (≤1.2e-11 m) |

**G3 PID results** (noise-free camera, servo truth plant, `results/g3/metrics_python.csv`). Gains: Kp = 3.339 rad/m, Ki = 3.853 rad/(m·s), Kd = 1.113 rad·s/m, from poles (s+3)(s² + 4.8s + 9).
S1: settling time 2.23–2.30 s, overshoot 21.4 % (caused by the PID zero, the same for every offset), no saturation.
S2 step (36 mm): settling 2.08 s. S2 circle (r = 40 mm, 4 s period): RMSE 2.09 mm after the 2 s ramp-in.
