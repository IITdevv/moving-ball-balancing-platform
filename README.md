# Moving Ball-Balancing Platform (MMAE 543)

This project models, controls and simulates a two-axis ball-on-plate tray on a belt-driven linear
carriage. MATLAB is the primary environment and Python is an independent re-implementation. Both
read `config/parameters.json`, and every trajectory, controller output and metric is cross-checked
between them.

> **This is a simulation-only project with nominal (assumed) physical parameters.** MATLAB–Python
> agreement shows the two implementations are consistent; it does not show the model is physically
> correct. The friction coefficient and servo dynamics are assumed model parameters.

## Clean setup (macOS, Apple Silicon)
```bash
brew install uv tectonic ffmpeg                       # Python manager, LaTeX engine, video encoder
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -e .         # numpy, scipy, pandas, matplotlib, control, pytest ...
```
MATLAB R2025b is also required, with Control System Toolbox. Simulink is needed only for the
block-model check (`matlab/simulink/verify_simulink.m`). The scripts call
`/Applications/MATLAB_R2025b.app/bin/matlab`; set `MATLAB=/path/to/matlab` to override.

## Reproduce everything
```bash
./run_all.sh                          # everything below (~60 min)
./run_all.sh g5 g6                    # selected gates only
./run_all.sh report                   # sizing sweep, figures and tables, demo video, Simulink check, PDFs
.venv/bin/python python/scripts/contact_study.py      # contact/friction study, both servo models
.venv/bin/python python/scripts/validity_table.py     # validity labels used by the report
```

`run_all.sh` runs:
- the Python and MATLAB test suites
- gates G1–G7 in both languages
- command-shaping gates `shape1` (first-order servo) and `shape2` (second-order servo)
- the function-level controller cross-check (`ctrl`)
- the strict MATLAB/Python cross-check of every expected trial

It stops at the first failure.

## Verification status
See `docs/verification_changelog.md` (Stages 0–5) and `docs/decision_log.md`.
- The strict cross-checker fails on any missing file or column, timestamp mismatch, one-sided NaN or
  differing failure flag. It is itself tested.
- The full rolling model and the contact force are checked against an independent inertial-frame
  rigid-body simulation.
- Contact loss (N ≤ 0) and slip (|F_t|/N > assumed μ_s) are failures.
- Each G4–G6 and shaping trial carries a validity label (`results/stage3/validity.csv`):
  - `valid`: no failure with either servo model
  - `servo-dependent`: valid only with the first-order servo
  - `invalid`

## Deliverables
| Item | File |
|---|---|
| IEEE two-column report | `report/ieee_report.pdf` (source `report/ieee_report.tex`; tables in `report/tables/` are generated) |
| Presentation | `report/presentation.pdf` (slide figures in `report/figures/slides/`, from `make_report_figures.py --slides`); timed script in `docs/presentation_script.md`; question preparation in `docs/viva_preparation.md` |
| Final consistency review | `docs/final_consistency_report.md` |
| Simulation demo video | `report/demo_feedforward_comparison.mp4` |
| Per-gate animations | `results/g2`, `g4`, `g5`, `g6` `*.mp4` |
| Requirement traceability | `docs/requirements_traceability.md` |
| Prototype workstream (not in the report) | `docs/simulation_to_hardware_checklist.md`, `docs/hardware_feasibility.md`, `docs/actuator_recommendation.md` |
| Simulink block model | `matlab/simulink/bbp_lqr_kf.slx` (built by `build_bbp_simulink.m`) |

## Individual entry points
| Task | MATLAB (`cd matlab; setup_paths;`) | Python |
|---|---|---|
| Tests | `run_all_tests` | `.venv/bin/python -m pytest -q` |
| G1 linear model | `g1_linear_analysis; export_designs` | `python/scripts/g1_linear_analysis.py`, `export_designs.py` |
| G2 open loop | `g2_openloop` | `python/scripts/g2_openloop.py` |
| G3–G6, shape1/2 | `run_control_matrix('g5')` | `python/scripts/run_control_matrix.py g5 --animate S5b:LQR-kf` |
| G7 robustness | `g7_robustness` | `python/scripts/g7_robustness.py` |
| Controller cross-check | `controller_crosscheck` (run after Python writes the inputs) | `python/scripts/controller_crosscheck.py [--compare]` |
| Trajectory cross-check | – | `python/scripts/crosscheck_csv.py g5` |

## Models (see `docs/model_derivation.md`)
- **Reduced quasi-static model** (4-state): used for linearization and controller design.
- **Full rotating-plate rolling model** (7 states, including ball spin): the **truth plant** for
  every simulation. Contact force and friction demand are recovered from it.
- **Servo:** first order, τ = 40 ms, with rate limit and tilt saturation. A second-order,
  acceleration-bounded servo (`full2`) is kept as a sensitivity variant.

## Controllers
| ID | Description |
|---|---|
| `PID` | Per-axis pole placement, filtered-derivative velocity, conditional-integration anti-windup |
| `LQR-diff` | Discrete LQR (Bryson weights) with the same filtered-difference velocity as PID |
| `LQR-kf` | Discrete LQR with a steady-state Kalman filter |
| `LQI-diff`, `LQI-kf` | LQR with position integrators |
| `LQRs-kf` | LQR and Kalman filter designed on the servo-augmented 6-state model |
| option `+FF` / `+FFp` | Carriage feedforward atan(a_c/g) / with preview of the *planned* profile |
| option `+SR` | Command shaping: rate- and acceleration-limited tilt command with exact discrete braking |

## Layout
- `docs/`: derivation, decision log, test plan, gate status, verification change log, actuator note
- `config/`: parameters, trial definitions, robustness grid, controller cross-check inputs, shared noise
- `matlab/`: `models/`, `controllers/`, `estimators/`, `trajectories/`, `simulations/`,
  `visualization/`, `analysis/`, `simulink/`, `tests/`
- `python/bbp/`: the same modules in Python. `python/tests/` holds pytest; `python/scripts/` holds
  entry points
- `results/<gate>/`: figures, animations, metrics tables and cross-check reports. Trajectory CSVs and
  videos are regenerated, not committed

Animations are drawn only from logged solver states. Frame timestamps are asserted against the
solver time grid.
