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

## Stage 3: simulation verification (2026-09-24)

**New or changed code (both languages unless noted):**
- Command shaping `Shaped`/`ShapedController` (`+SR`), with exact discrete braking (`brake_speed`)
  that also brakes toward the tilt stop.
- `make_controller` parses `+`-separated options and rejects unknown ones.
- Analytic circle-reference derivatives `ref_circle_derivs`.
- Shaping gates `shape1` (first-order servo) and `shape2` (second-order servo).
- Function-level controller cross-check (`controller_crosscheck.py` / `.m`, sharing one input file).
- `validity_table.py`.
- `run_all.sh` adds the `shape1`, `shape2` and `ctrl` gates and fixes the input ordering.

**Defects found and fixed during Stage 3 (caught by the new tests):**
1. The first shaper braked with the continuous √(2a|e|) rule. In discrete time it limit-cycled
   (±0.01 rad at 25 Hz) and overshot by 30 mrad. That also made MATLAB/Python differences grow
   chaotically, from 1e-10 to 2.5e-3.
2. The shaper still needed unbraked stops (−51.75 rad/s²) when clipped at the ±15° stop. Fixed by
   braking toward the stop, using the exact discrete stopping distance (tested to 1e-12).
3. The circle reference's finite-difference derivatives. See D25.

**Verification (executed):**

| Check | Result |
|---|---|
| Controller cross-check: 16 variants × 400 samples on identical inputs (noise, saturation burst, dropouts, FF/preview/shaping) | Max difference 1.9e-13 |
| Closed-loop replay against DOP853 (rtol 1e-12) with the engine's commands, impulses and profile breakpoints | < 1e-8 for both servo models |
| Latency | Exact delay for L = 0, 1, 3 |
| Logging | Synchronized: times, a_c at the sample instant, ZOH commands, carriage profile |
| Dropouts | Appear as NaN measurements |
| Determinism | Bit-identical reruns |

**Test suites:**
- Python: 117 passed (`.venv/bin/python -m pytest -q`).
- MATLAB: 39 passed (`runtests('tests')`).
- Strict cross-check: G2–G7 plus shape1/shape2 (**330** trajectories; the "450" in the Stage 3 commit message was an arithmetic error: 202 + 64 + 64), the `full2` check, and G1/design comparisons all PASS.

**Reproduction against the Stage 2 tables:**
- G6, G7 and every non-circle row: **identical**.
- Circle rows (8) changed by D25. Example: G5 S2circ LQR-kf RMSE 1.004 → 0.996 mm.
- Failure flags: identical everywhere.
- Circle MATLAB/Python agreement: 1.2e-11 → 1e-16 m.

**Command shaping** (8 noisy scenarios; `results/shape1`, `results/shape2`, `results/stage3/validity.csv`):

| Controller | Valid under both servo models | Change with +SR |
|---|---|---|
| PID | 1/8 | → 7/8 |
| LQR-diff | 3/8 | → 8/8 |
| LQR-kf, LQR-kf+FFp | 8/8 | 8/8; friction margin improves (max μ_req 0.13 → 0.07/0.04, min N/m 2.7 → 6.4 m/s², first-order servo) |

- **Cost of shaping:** mean RMSE +3–9 %. S-curve peak for LQR-kf+FFp 5.29 → 6.77 mm.
- **G4–G6 labels:** PID 8/17, LQR-diff 4/14, PID+FF 1/3 and LQR-kf+FF 1/3 are `servo-dependent`.
  LQI-diff 2/6 and LQI-kf 2/11 are `invalid`. LQR-kf and LQR-kf+FFp are `valid` in every trial.
- Averages over failed second-order runs cover truncated trajectories. Use the validity labels, not
  those averages.

## Stage 4: report consolidation (2026-09-24)

**Defect found while building the tables (fixed, both engines):**
- The contact state at t = 0 was logged but **not checked**. It was also evaluated from an
  inconsistent snapshot (pre-impulse velocity with the post-command servo rate).
- It is now evaluated at t = 0⁺, after the first command update and its velocity jump, and checked
  like every other step.
- Regression tests: Python `test_contact_state_at_t0_is_checked_after_first_command_update`,
  MATLAB `test_t0_contact_checked`.
- `test_engine_flags_contact_loss` now starts with the plate already held at +0.26 rad. Its level
  start was, correctly, a t = 0⁺ violation that pre-empted the flip under test.

**Effect (full rerun of every gate, both languages):**

| What | Result |
|---|---|
| Failure flags | Unchanged everywhere |
| Validity labels | Unchanged |
| Tracking metrics of all valid runs | Bit-identical |
| The 9 runs that already failed | Now stop at t = 0⁺ instead of 1 ms (their truncated metrics are not reported) |
| Contact diagnostics at t = 0 | Corrected. PID S1c max μ_req 0.204 → 0.157; that run was never a real exceedance |

**Tests:** Python 118 passed, MATLAB 40 passed. All 330 trajectories, all tables, the controller
cross-check (16 × 400) and the `full2` check pass.

**Paper (`report/ieee_report.tex`, 7 pages):**
- New subsection on contact reaction and rolling feasibility.
- The second-order servo is described as a sensitivity variant.
- Command shaping described in the controller section.
- Verification paragraph: 330 trajectories, controller-level check, DOP853 replay, test counts.
- Regulation figure moved to S1a (S1c LQI is now invalid).
- Validity marks in Tables II and III.
- New subsection "Physical validity and command shaping" with Table IV.
- G7: 6 failures listed and explained.
- Discussion, limitations and conclusion updated.
- Every quoted number was re-derived from the result files. Two of my own drafting errors were
  caught this way: "twice" → four times (Δθ/τ²), and the hollow-ball μ is 0.23 at t = 0⁺, not 0.31.
  The maximum MATLAB/Python position difference is 1.6e-14 m, not 4e-16.

**Slides:** 13, with a new slide on contact and friction and updated failure counts. The script is
updated too.

## Stage 5: hardware feasibility (2026-09-24)
**New:**
- `config/parameters.json` → `hardware` (ASSUMED values).
- `python/bbp/hardware.py`: tray properties, linkage Jacobian, virtual-work servo torques, push-rod
  and support loads, workspace checks, carriage and camera requirements.
- `python/scripts/hardware_sizing.py`.
- `python/tests/test_stage5_hardware.py` (6 tests):
  - Jacobian = −l_h/a at level, with 90° transmission
  - power balance τ·θ̇ = M·Ω to 1e-6
  - static lever arm
  - pure-inertia limit
  - workspace reachable and well conditioned
- `docs/hardware_feasibility.md`.

**Scope:** the sizing module is Python only. The linkage inverse kinematics it relies on is
cross-checked in both languages.

**Findings (with assumed masses):**

| Item | Result |
|---|---|
| Linkage | Reachable over ±15°². Horn ±39.3°. Transmission 47–125°. cond(J) ≤ 1.34. No rod or post interference |
| Servo peak torque, unshaped | 0.21 N·m (with safety factor: 0.52) |
| Servo peak torque, +SR | 0.069 N·m (with safety factor: 0.17) |
| Horn speed | ≤ 8.2 rad/s unshaped, ≤ 6.6 rad/s with +SR |
| Push-rods | ≤ 6 N |
| Supports | ≤ 5 N |
| Carriage | 4 N, 0.025 N·m, 750 rpm |
| Camera | ≥ 90 px across, ≤ 1 ms exposure, ≤ 20 ms latency |

**Model caveat found:** the servo rate limit is expressed in plate coordinates, so an 8 rad/s plate
rate means ≈ 19 rad/s at the horn. Restate it in horn coordinates after servo identification.

**Outputs:** `results/stage5/`.

## Report scope decision (2026-09-24)
The author chose a **simulation-only** report. The paper and slides no longer contain:
- hardware sizing (the "two or three tilt motors" section and its figure)
- servo horn and push-rod specifics
- prototype or measurement language

Changes:
- μ_s and the shaping limits are described as assumed model parameters and design choices.
- The animation's actuation is described as a schematic.
- The 8° tilt-authority result is kept, as a simulation finding in the robustness section.
- Test count in the paper: 124 Python and 40 MATLAB.

The paper is 7 pages and the slides are 12. Stage 5 documents remain in `docs/` as supplementary
material.

## Stage 6: final consistency pass and freeze (2026-09-24)
Full record: `docs/final_consistency_report.md`.

**Report (7 pages):** claims about rolling validity limited to nominal-parameter trials, with the
G7 20 ms-servo exception stated; "most robust" replaced by "smallest excursion in 13 of 15
conditions"; "Five findings"; LQI t = 0⁺ failures described as slip with contact kept (N/m ≈ 0.5,
μ_req 1.4–1.8); first-order-servo impulse limitation spelled out (118 mm/s separation jump); G7 noted
as first-order-servo only; the six models named together; physical validation named as future work.

**Slides:** 12 main + 4 backup (exact demo video frames). Test count 124 + 40. Figures redrawn for
projection by `make_report_figures.py --slides` (same data; paper tables byte-identical). Added: why
the plant is unstable, the servo-impulse caveat, a simulated-vs-experimental conclusions slide.

**Pipeline:** `run_all.sh` builds the slide figures and backup frames; the `hw` step now runs the
MATLAB side of the second-order-servo cross-check (`stage2_full2_check`) instead of passing `hw` to
`run_control_matrix` as a gate name (which ended the MATLAB batch with an error after all other
MATLAB work).

**Docs:** presentation script rewritten (9:00); `docs/viva_preparation.md`;
`docs/simulation_to_hardware_checklist.md` (prototype workstream, not part of the report).

**Results:** unchanged. 124 Python and 40 MATLAB tests pass; 330/330 trajectories (max 1.59e-14 m);
16 controllers × 400 samples (max 1.83e-13); Simulink 6.94e-17 m.
