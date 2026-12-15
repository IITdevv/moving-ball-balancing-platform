# Moving Ball-Balancing Platform

A two-axis ball-on-plate tray mounted on a belt-driven linear carriage: modeling, optimal control,
state estimation and simulation-based validation, with an ongoing physical prototype and a research
extension on coordinated carriage–tray control.

**[▶ Try the live demo](https://iitdevv.github.io/moving-ball-balancing-platform/)**: the carriage runs along its
track while the tray keeps the ball centered. You can drive it yourself.

![Simulated carriage move at 2 m/s²: without control the ball leaves the tray; feedback recovers it; feedback plus preview feedforward keeps it almost still](docs/media/moving_carriage.gif)

*The same carriage move three ways, drawn from logged simulation states: no control, feedback only, and
feedback with preview feedforward. [Full video](https://github.com/IITdevv/moving-ball-balancing-platform/releases/tag/sim-v1.0).*

**Author:** Devarshi Patel, M.S. Autonomous Systems and Robotics, Illinois Institute of Technology.
An independent project that grew out of my MMAE 543 (Modern Control Systems, Fall 2026) coursework. It is
not the project I submitted for that course: that one is the fixed-base
[ball-and-plate controller](https://github.com/IITdevv/Stationary-Plate-ball-CONTROL).

> **Read this first.** Every numerical result in this repository is a **simulation result obtained
> with nominal (assumed) physical parameters**. No hardware experiment has been performed yet.
> MATLAB–Python agreement shows that two independent implementations are consistent (verification).
> It does not show that the model matches a real tray (validation).

## Project status

| Workstream | Status | Where |
|---|---|---|
| **1. Simulation study** (tray on the moving carriage) | **Complete and frozen** at tag `sim-v1.0` (`f7e7721`) | `matlab/`, `python/`, `config/`, `report/`, `results/`, `docs/` |
| **2. Physical prototype** | Design stage; nothing built or measured. Stage 1 balances the ball with the tray standing still (`stationary-tray` documents). Stage 2 mounts it on the moving carriage and track | `prototype/` |
| **3. Integrated carriage–tray control** | Research extension (the carriage becomes a controlled input). Separate branch | branch `research/integrated-control` |
| **4. Experimental validation** | Future work, after stationary balancing works on hardware | — |

The report and presentation (`report/`) cover workstream 1 only and are not changed by later
work.

## The problem

The carriage acceleration a_c (up to 2 m/s²) pushes the ball relative to the tray. The plant has two
tilt inputs (α, β) and two camera outputs (x, y), is open-loop unstable (two double integrators), and
the camera measures only position. In `sim-v1.0`, the carriage follows a planned profile, and a_c is a
**measured, matched disturbance** handled by feedback plus feedforward.

## Models

| Model | Use |
|---|---|
| Reduced quasi-static rolling model, ẍ = γ(g sin α − a_c cos α), γ = 5/7 | Linearization and controller design |
| **Full rotating-plate rolling model** (7 states incl. ball spin), verified to 1e-8 m against an independent inertial rigid-body simulation | **Truth plant** for every simulation; contact force and friction demand recovered from it |
| First-order tilt servo (τ = 40 ms, 8 rad/s) | All reported results |
| Second-order, acceleration-bounded servo | Sensitivity variant |
| Six-state Simulink block model | Checks one stationary case (block-level integration only) |

Derivations: `docs/model_derivation.md`.

## Controllers

PID (pole placement) baseline; discrete LQR (Bryson weights); LQI; LQR with a steady-state Kalman
filter; a servo-aware LQG (LQRs-kf). Options: acceleration feedforward (FF), preview of the planned
carriage profile (FFp), and rate/acceleration command shaping (+SR). All run at 50 Hz with the same
limits and noise.

## Verification (sim-v1.0, final run 2026-09-24)

| Check | Result |
|---|---|
| Python / MATLAB unit tests | 124 / 40 passed |
| Strict MATLAB–Python trajectory cross-check (fails on any missing file, column, timestamp, NaN pattern or failure flag) | 330/330 trajectories, max position difference 1.6e-14 m |
| Controller cross-check (identical inputs) | 16 controllers × 400 samples, max difference 1.8e-13 |
| Simulink vs script engine (one stationary case) | 6.9e-17 m |
| Full model vs independent inertial reference | 1e-8 m; contact force to 1e-6 g |

Full record: `docs/verification_changelog.md`, `docs/final_consistency_report.md`.

## Key simulation results (nominal parameters)

- **Carriage move at 2 m/s²:** feedback alone gives a 40.3 mm peak ball displacement. Feedforward
  reduces it to 14.4 mm, and preview feedforward to 5.3 mm.
- **Robustness:** the servo is the dominant uncertainty.
  - Designs on the ideal tilt model keep 26–34° phase margin.
  - The servo-aware LQG gives 42° and a 133 ms delay margin.
  - In a 120-run nonlinear uncertainty grid, 6 runs fail.
- **Pure rolling:**
  - LQR with a Kalman filter (with or without preview) keeps pure rolling in every
    nominal-parameter trial under both servo models.
  - Controllers using differentiated measurements need command shaping to stay valid.
  - The friction coefficient μ_s = 0.2 is an assumption, not a measurement.

## Install and reproduce

Tested on macOS (Apple Silicon), Python 3.12, MATLAB R2025b with the Control System Toolbox (Simulink
only for the block-model check).
```bash
brew install uv tectonic ffmpeg
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -e .
./run_all.sh                 # all gates, cross-checks, figures, report and slides (~55 min)
./run_all.sh g5 g6           # selected gates only
.venv/bin/python -m pytest -q
```
Set `MATLAB=/path/to/matlab` if MATLAB is not at `/Applications/MATLAB_R2025b.app/bin/matlab`.

The repository tracks sources, configuration, figures, metrics tables and cross-check reports.
Trajectory CSVs and animations (about 1.3 GB) are **regenerated** by `run_all.sh` and not tracked. The
demo video is attached to the GitHub release rather than committed.

| Task | MATLAB (`cd matlab; setup_paths;`) | Python |
|---|---|---|
| Tests | `run_all_tests` | `.venv/bin/python -m pytest -q` |
| G1 linear model | `g1_linear_analysis; export_designs` | `python/scripts/g1_linear_analysis.py` |
| G2 open loop | `g2_openloop` | `python/scripts/g2_openloop.py` |
| G3–G6, command shaping | `run_control_matrix('g5')` | `python/scripts/run_control_matrix.py g5` |
| G7 robustness | `g7_robustness` | `python/scripts/g7_robustness.py` |
| Cross-checks | `controller_crosscheck` | `python/scripts/crosscheck_csv.py g5`, `controller_crosscheck.py --compare` |
| Contact and validity | `stage2_full2_check` | `python/scripts/contact_study.py`, `validity_table.py` |

## Repository structure

| Path | Contents |
|---|---|
| `config/` | Shared parameters, scenarios, robustness grid, shared noise sequence |
| `matlab/` | Models, controllers, estimators, trajectories, simulations, analysis, visualization, Simulink, tests |
| `python/bbp/` | Independent Python implementation; `python/tests/` (pytest), `python/scripts/` (entry points) |
| `results/` | Figures, metrics tables and cross-check reports per gate |
| `report/` | IEEE paper and slides (LaTeX sources, figures, generated tables) |
| `docs/` | Model derivation, decision log, verification change log, consistency report, presentation script, viva preparation, simulation-to-hardware checklist |
| `prototype/` | Physical-prototype workspace: design studies, experimental model (pivot offset), bench-test protocols |

## Branches and tags

| Ref | Meaning |
|---|---|
| tag `sim-v1.0` | Verified simulation baseline. Never moved |
| `main` | `sim-v1.0` plus prototype design work and repository documentation |
| `research/integrated-control` | Coordinated carriage–tray control research, branched from `sim-v1.0`; never merged into the baseline |

## Citation and license

Citation metadata: `CITATION.cff`. **No license has been chosen yet**, so no reuse rights are granted.
Code development was assisted by an AI coding assistant (Claude, Anthropic). The author defined the
physics, requirements and acceptance tests, and every reported number comes from executed,
cross-checked simulations.
