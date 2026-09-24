# Verification change log (corrective pass, started 2026-09-24)

## Stage 0: baseline (no changes)
- Python `pytest`: 67 passed. MATLAB `runtests('tests')`: 30 passed. Cross-check: 215 PASS lines.
- **Audit findings:**
  - Confirmed defect: B (cross-check could pass silently).
  - Confirmed with a result change pending: C (the contact check ignores rotation; G4 S1c LQI reaches N/m = −0.54).
  - Documentation only: A, F, G, H.
  - Already addressed, extra tests pending: E.
  - Needs investigation: D.
- **Missed by the audit:**
  - The first-order servo produces instantaneous tilt-rate jumps: up to 118 mm/s plate normal-velocity jumps under the ball.
  - The G7 8° case was inconsistent (controllers assumed 15°).
  - The anti-windup note was wrong.
  - The settling metric is noise-limited.

## Stage 1: confirmed corrections (2026-09-24)

| Change | Original behaviour | Reason | Files | New tests | Effect on reported numbers |
|---|---|---|---|---|---|
| Strict cross-check | Iterated over existing Python files. Compared only the columns both sides had. No timestamp check. `nanmax` ignored one-sided NaN in tables. Missing inputs → exit 0 | Silent passes on missing or corrupted data (reproduced in Stage 0) | `python/bbp/crosscheck.py`, `python/scripts/crosscheck_csv.py` | `python/tests/test_crosscheck.py` (21 tests, including 17 sabotage cases that must fail) | None. All 202 trajectories plus all tables pass under the strict rules (same maximum differences as before) |
| MATLAB metrics `fail_reason` | Dropped before writing, so the tables differed in columns | Required for the strict failure-status comparison | `matlab/analysis/bbp_metrics.m`, `run_control_matrix.m`, `g7_robustness.m` | – | Adds a column only |
| MATLAB zero-error overshoot guard | 0/0 already gave NaN, but implicitly | Make it explicit and tested (audit A) | `matlab/analysis/bbp_metrics.m` | `matlab/tests/test_stage1_metrics.m` (2); Python mirror test (1) | None. G3–G6 MATLAB tables match the unchanged Python tables with the same maximum relative differences as before (4.61e-6, 4.61e-6, 4.48e-6, 3.60e-6) |
| G7 8° case | Controllers clipped at 15° while the plant stopped at 8° | Unrealistic; inflated PID/LQI error | `config/robustness_g7.json` (`design_overrides`), `python/scripts/g7_robustness.py`, `matlab/simulations/g7_robustness.m` | – | **Only `tilt_8deg` rows changed.** S4 peak: PID+FF 51.1→43.1, LQR-kf+FFp 20.3→19.7, LQI-kf+FF 62.9→52.5, LQRs-kf+FFp 18.8→16.6 mm. These now equal the sizing-sweep values. Still 1/120 failures (LQI, τ = 120 ms); LQRs is still best in 13/15 |
| Documentation | Anti-windup note said "back-calculation". Q wording ambiguous. Simulink scope overstated. "Two actuators suffice" | Accuracy | `config/parameters.json`, `controllers.py`, `bbp_kalman*_design.m`, `report/*.tex`, `docs/*` | – | Text only |

**Pre-change backup note:** the attempt to back up the MATLAB G3–G7 tables failed (a zsh glob error)
before they were regenerated. MATLAB's numbers being unchanged is established instead by comparing
the new MATLAB tables with the untouched Python tables, as above. The old Python G7 tables were
backed up and used for the G7 diff.

**Still open (next stages):**
- C/D: contact-force recovery and friction feasibility, and the servo rate-jump idealization.
- E: extra mechanics tests.
- The Simulink check exercises neither saturation nor noise.
- The carriage-acceleration measurement is perfect apart from gain error.
- Hardware sizing.

## Stage 2: physics verification (2026-09-24)

**New code (both languages):**
- `contact_full`, `mu_required`, `contact_state`.
- Second-order servo `servo2_accel` / `f_servo2_full` (variant `full2`).
- `impulse_normal_jump` diagnostic.
- Engine contact and slip failure flags.
- Log columns `n_contact` and `mu_req`.
- Metrics `n_contact_min`, `mu_req_max`, `impulse_sep_mm_s`.
- `config/parameters.json`: `contact.mu_s_provisional = 0.2` and `actuator.second_order` (both provisional).

**New tests:** 14 Python (`test_stage2_physics.py`) and 4 MATLAB (`test_stage2_physics.m`).

**Verification results (executed):**

| Check | Result |
|---|---|
| Contact force vs the independent inertial rigid-body solution | Agrees to 1e-6·g on 3 random two-axis motions with an accelerating carriage and nonzero ball velocity and spin |
| Full model vs the inertial reference | Agrees to < 1e-8 m on 5 further random motions (1 s each) |
| `_omega` vs vee(Ṙ Rᵀ) | 1e-10 rad/s |
| RK4 convergence | Error ratios 15.8 and 13.6 when halving dt (4th order). The two formulations agree to 2e-12 m at dt = 2.5e-5 s |
| `full_impulse` | Equals the limit of a smooth rate ramp of duration d. The error falls 10× when d falls 10× |
| Quasi-static contact limit | N/m = −f·n and μ = (1−γ)·tan(tilt), to 1e-12 |
| MATLAB vs Python for `full2` | 2.6e-16 m on 2 trials. Contact function matches the Python reference values to 1e-12 |

**Test suites:** Python 103 passed. MATLAB 36 passed. All G2–G7 cross-checks PASS under the strict checker.

**Changes to reported results** (the paper and slides still show the Stage 1 values and will be updated in Stage 4):

| Gate | Failures before → after | Runs affected |
|---|---|---|
| G4 | 0 → 2 | LQI-diff S1c/S1d: slip at t = 1 ms |
| G5 | 0 → 2 | LQI-kf S1c/S1d: slip at t = 1 ms |
| G7 | 1 → 6 | All four controllers with τ = 20 ms (contact/slip at t = 1 ms); LQI-kf+FF with the hollow ball (μ_req 0.31) |
| G3, G6 | unchanged | G6 is valid throughout: min N/m 8.97, max μ_req 0.077 |

Every new failure occurs in the first step after a large initial command step (8–15°) with the ball
30–60 mm off-centre. The first-order servo's post-jump deceleration −θ̇/τ exceeds g at the ball.

**Servo-model sensitivity** (`results/stage2/contact_study.csv`, 71 G4–G6 trials × 2 servo models):
- LQR-kf and LQR-kf+FFp: **0 failures under both models**.
- PID: 0 → 8 failures with the second-order servo. LQR-diff: 0 → 4.
- Cause: noise-driven command chatter becomes large bounded accelerations that exceed μ_s = 0.2 or
  unload the contact. The first-order model hides these inside unassessable impulses.
- Moving-base headline: LQR-kf+FFp peak 5.29 mm (first-order) vs 5.82 mm (second-order).

**Implications:**
1. The pure-rolling results for the Kalman-filter designs are robust to the servo model.
2. Conclusions about PID and LQR-diff under camera noise depend on the servo idealization and must be
   flagged as outside validity for chatter-heavy command signals.
3. For hardware: shape the commands (slew/acceleration limits) and use estimators, not
   differentiated camera data.
4. Measure μ_s and identify the servo's acceleration response (Stage 5).

**Open:**
- μ_s and the servo dynamics are provisional.
- The paper, slides and gate tables need regenerating (Stage 4).
