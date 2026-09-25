# E2: ball capture, tilt-only vs coordinated control (first result)

**Status:** research result, 2026-09-24, branch `research/integrated-control`. **Python-only, not
MATLAB cross-checked.** It rests on the entry gate: the joint engine reproduces the frozen engine
to ≤ 1e-12 m. Simulation with nominal (assumed) parameters; not a hardware result.

**Reproduce:** `.venv/bin/python research/e2_capture.py` → `results_int/e2/` (copied to
`research/results/e2/`: `e2_runs.csv`, `e2_summary.json`, `e2_capture.png`).

## Setup

- **Scenario:**
  - The ball enters at x₀ = −80 mm moving inward at v₀ = 0.10–1.30 m/s (steps of 0.05), with y = 0.
  - It must be stopped and brought within 5 mm of the centre with no rim contact, contact loss,
    slip (μ_s = 0.2, assumed) or carriage-travel violation.
  - The carriage must end at rest (|V_c| < 10 mm/s). Run length 4 s.
- **Plant and sensing:**
  - Frozen full rotating-plate model, both servo models.
  - 1 mm camera noise (the shared `sim-v1.0` sequence).
  - Ideal acceleration-controlled carriage (level 0) with v ≤ 0.5 m/s, a ≤ 2 m/s², jerk ≤ 20 m/s³
    and the ±0.22 m soft travel limit, enforced by the tested look-ahead limiter.
- **Estimator:** the frozen steady-state Kalman filter in every controller, told the applied tilt and
  carriage acceleration. It starts with a **zero velocity estimate**, as in `sim-v1.0`: the ball's
  entry speed is unknown to the controller at first.
- **Controllers:**

| ID | Tray | Carriage |
|---|---|---|
| R | Frozen LQR-kf (± command shaping +SR) | At rest |
| B | Frozen LQR-kf (± +SR), no carriage feedforward | Rule-based planner: follow the ball at a_max when the tilt-only stopping distance would exceed a 70 mm budget; otherwise return home (ω_n = 2 rad/s) |
| A | Joint discrete LQR on [x, vₓ, X_c, V_c] with inputs (α, a_c); Bryson weights: ball and tilt as in LQR-kf, X_c ≤ 0.15 m, V_c ≤ 0.5 m/s, a_c ≤ 2 m/s²; y-axis from the frozen LQR-kf (± +SR on the x tilt) | From the same LQR |

## Results

![E2](results/e2/e2_capture.png)

(In the friction panel, B coincides with R wherever B's carriage stays at rest.)

**Without command shaping, every controller fails right after entry, under both servo models.**
From −80 mm, the first commands demand a large tilt step. The contact unloads or the ball slips at
t ≈ 0⁺ (tilt-only: 25/25 runs fail with the first-order servo; 18 contact loss + 7 slip with the
second-order servo). Capture from the rim needs shaped commands. The comparison below uses +SR
throughout.

| Captured entry speeds (+SR) | 1st-order servo | 2nd-order servo |
|---|---|---|
| R: tilt only | 0.10–0.40 m/s | 0.15–0.35 m/s (slip at 0.10 and 0.40) |
| B: hierarchical | 0.10–0.50 m/s | 0.15–0.35 m/s (slip at 0.10 and 0.40–0.50, μ_req up to 0.34) |
| **A: joint LQR** | **0.10–0.50 m/s** | **0.10–0.50 m/s** |

| At matched speeds (+SR) | R: tilt only | A: joint LQR |
|---|---|---|
| Time to stay within 5 mm, v₀ = 0.20 / 0.35 m/s (1st-order) | 0.76 / 1.06 s | **0.27 / 0.64 s** |
| Same, 2nd-order servo | 0.74 / 1.09 s | **0.27 / 0.60 s** |
| Max μ_req over captured runs (1st / 2nd-order) | 0.077 / 0.145 | 0.144 / 0.178 |
| Min N/m over captured runs (1st / 2nd-order) [m/s²] | 4.96 / 2.89 | 6.04 / 3.26 |
| Carriage travel used | 0 | 20–56 mm up to 0.35 m/s; 135 mm at 0.50 m/s (of 220 mm) |

Above the captured range, every controller fails by rim contact. The ball was never pushed further
out than its entry point in any captured run.

## Against the decision rule set in advance

The rule (feasibility study §5): **useful** if the capture envelope improves by ≥ 20 % without
worsening μ_req max by > 10 % or adding failures, under both servo models.

| Criterion | A: joint LQR+SR | B: hierarchical+SR |
|---|---|---|
| Envelope ≥ +20 %, both servo models | **Met:** 0.40 → 0.50 m/s (+25 %); 0.35 → 0.50 m/s (+43 %, contiguous range from 0.15) | Not met: +25 % with the first-order servo, 0 % with the second-order |
| No added failures | **Met:** no slip or contact failure in 0.10–0.50 m/s in either servo model; tilt-only slips at 0.10 and 0.40 (2nd-order) | Not met: slips at 0.40–0.50 (2nd-order) |
| μ_req max not > 10 % worse | **Not met:** 0.144 vs 0.077 (+87 %) and 0.178 vs 0.145 (+23 %). Still below the assumed 0.2, with a margin ≥ 0.022 | Not met |

**Verdict:**
- **Mixed; not "useful" under the rule as written.** The joint controller gives a clear, robust
  capture and settling improvement, but at a higher friction demand.
- The hierarchical rule-based planner is **not robust**: it chases at full acceleration and causes
  slip with the bounded-acceleration servo.
- This is recorded as evidence. The rule is not changed after the fact.

## Interpretation (analysis, not a claim)

- **The benefit comes from transient authority, as predicted:** the carriage follows the ball and
  takes over part of the braking while the shaped tilt is still ramping. The carriage then returns to
  rest, so the net relative-velocity contribution is zero (feasibility study §3).
- **Tilt-only capture (0.40 m/s) is far below the no-lag kinematic bound (0.80 m/s).** The main
  causes:
  - the zero initial velocity estimate: the filter first "corrects" the ball toward the centre, which
    speeds it up;
  - the command shaping ramp;
  - the servo lag.

  The coordinated result (0.50 m/s) is likewise far below the unconstrained 1.20 m/s bound, as
  expected.
- **The higher friction demand** comes from the joint controller combining tilt and carriage
  acceleration at the same time. It is a design (weighting) outcome, not a physical necessity.

## Possible next steps (each a new, pre-declared experiment)

1. **E2b:** joint LQR with a friction-aware weighting (heavier a_c penalty or a μ_req constraint via
   MPC). Target: keep the +25 % envelope with μ_req max within +10 % of tilt-only.
2. **E2c (all controllers equally):** initialise the estimator velocity from the first two frames.
   This separates estimator start-up from control authority.
3. **E1:** coordinated transport, as the reference experiment. The analysis predicts little gain in
   transport time under the current carriage limits.
4. Carriage level 1 (first-order drive response, τ_c sweep) before any conclusion is used for
   hardware.
