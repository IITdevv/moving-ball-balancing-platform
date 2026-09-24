# Simulation-to-hardware transition checklist

This file belongs to the **prototype workstream**. It is not part of the MMAE 543 simulation
submission (`report/`). Every number below is either a simulation result under the nominal (assumed)
parameters or a design assumption. None of them is a measured hardware value.

## A. Simulation completion gate

"Complete" means verified for its stated assumptions and test scenarios, not perfect.

| # | Criterion | Evidence | Status (2026-09-24) |
|---|---|---|---|
| 1 | Core models pass their verification tests | Full model vs independent inertial rigid-body DAE (1e-8 m); contact force vs direct solution (1e-6 g); linearization vs finite differences; closed-form limiting cases | Met: 124 Python and 40 MATLAB tests pass |
| 2 | MATLAB and Python reproduce the required experiments | Strict cross-check: 330/330 trajectories (max position difference 1.6e-14 m); 16 controllers × 400 samples (≤ 1.8e-13) | Met: 330/330 PASS on 2026-09-24 (max 1.59e-14 m); controllers ≤ 1.83e-13 |
| 3 | Controller and estimator behaviour validated in the specified scenarios | G3–G6 tables; Kalman covariance check; dropout test S5b | Met |
| 4 | Contact and rolling feasibility implemented and understood | N > 0 and μ_req ≤ μ_s checked every 1 ms, including t = 0⁺; validity labels in `results/stage3/validity.csv` | Met |
| 5 | Important actuator limitations identified | Servo is the dominant uncertainty (G7); first-order servo rate jumps are unassessed impulses; second-order sensitivity study; command shaping | Met; stated in the report (§II-E, §V-G) |
| 6 | Reproducibility pipeline runs end to end | `./run_all.sh` | Met: `./run_all.sh` exit 0 (54 min); `hw` step fixed and rerun, exit 0 |
| 7 | Remaining limitations documented, not hidden | Report §VI, `docs/verification_changelog.md` | Met: overclaims corrected; `docs/final_consistency_report.md` §4 |

**Gate decision (2026-09-24): passed.** Freeze the simulation at this version as the reference model and
begin physical implementation with the stationary two-axis tray (section D, step 1). Later model
changes driven by measurements go into a separately documented experimental model, not this one.

## B. Preliminary requirements carried from the simulation

These are *requirements to check against real parts*, not specifications.

| Quantity | Preliminary requirement | Source (simulation) |
|---|---|---|
| Tilt range | ≥ ±13° usable; ±15° command limit | Preview FF uses ≤ 12.9° on the 2 m/s² move; nothing is gained beyond about 13° (G7 tilt sweep) |
| Servo response (plate tilt) | Time constant about 40 ms; 80 ms still valid; 120 ms fails for LQI | G7 grid |
| Servo rate (plate tilt) | ≥ 3 rad/s with command shaping | G7 `rate_3rad_s`, 0 failures; +SR uses 3 rad/s and 50 rad/s² |
| Servo model | Must be **identified** before controller tuning | G7: the servo model is the dominant uncertainty; a faster 20 ms first-order servo fails at t = 0⁺ |
| Friction | μ_s comfortably above 0.185 | Largest μ_req over all valid runs is 0.185; μ_s = 0.2 is assumed, so the margin is small |
| Sampling | 50 Hz; total latency ≤ 2 samples | G7 `latency_2` valid; PID unstable at 3 samples (Table margins) |
| Position noise | σ ≤ 1 mm nominal; 4 mm still valid | G7 `noise_4mm`, 0 failures |
| Velocity estimation | Kalman filter, not differentiated camera data | G5 and command-shaping validity results |
| Carriage motion | S-curve, 0.4 m, 0.5 m/s, 2 m/s², 20 m/s³; a_c known to ±20 % | G6; G7 `ac_gain` cases |
| Controller to start with | LQR-kf (+FFp for planned moves), +SR on first hardware | Valid under both servo models; shaping doubles the contact margin |

Assumption-based sizing (servo torque, linkage, carriage belt, camera) is in
`docs/hardware_feasibility.md`. It uses assumed masses and geometry and must be redone with real parts.

## C. First things to measure on hardware

These feed straight back into `config/parameters.json`, then rerun the affected studies.

1. Servo step and chirp response under load: τ or (ω_n, ζ), rate and acceleration limits, deadband.
   Rerun G7 and the contact study.
2. Ball–tray static friction μ_s (slip-onset test, `docs/hardware_feasibility.md` §4). Rerun
   `contact_study.py` and `validity_table.py`.
3. Camera latency and noise on a static ball. Rerun the latency cases.
4. Horn-angle to plate-angle calibration (linkage kinematics).

## D. Hardware sequence (after the gate)

Stationary first; the carriage only after reliable stationary balancing.

| Step | Work | Acceptance, compared with simulation |
|---|---|---|
| 1 | Detailed mechanical design, stationary two-axis tray | Reaches ±15° with the linkage; clearances checked in CAD |
| 2 | CAD and assembly | All ±15° corners reachable; rods do not bind; backlash measured and recorded |
| 3 | Actuator selection and identification | Meets section B with real datasheets; step and chirp tests give τ or (ω_n, ζ), rate and acceleration limits |
| 4 | Friction measurement | μ_s from the slip-onset test, repeated ≥ 5 times; compare with 0.185 |
| 5 | Camera selection and calibration | σ ≤ 1 mm static; latency measured; homography checked at tilt |
| 6 | Stationary balancing (LQR-kf+SR) | Settles from 50 mm; compare with S1a after updating parameters from steps 3–5 |
| 7 | System identification and comparison | Rerun the simulation with identified values; report the mismatch |
| 8 | Carriage integration (carriage stationary) | No change from step 6 beyond noise |
| 9 | Moving-base experiments (0.5 → 1 → 2 m/s²) | Compare peak displacement with S4 at matched parameters |
| 10 | Model-mismatch and performance evaluation | Measured vs simulated, with repeat spread |

## E. Documentation separation

| Workstream | Location |
|---|---|
| MMAE 543 simulation submission | `report/`, `docs/model_derivation.md`, `docs/verification_changelog.md`, `results/` |
| Prototype development | this file, `docs/hardware_feasibility.md`, `docs/actuator_recommendation.md` |
| Experimental results (once they exist) | a new `experiments/` folder, raw data unedited, each result labelled measured / identified / simulated / assumed |
