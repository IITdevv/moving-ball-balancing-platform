# Moving Ball-Balancing Platform (MMAE 543)

This project models, controls and simulates a two-axis ball-on-plate tray on a belt-driven linear
carriage. MATLAB is the primary environment and Python is an independent re-implementation. Both
read `config/parameters.json`, and every trajectory and metric is cross-checked between them.

> **Everything here is simulation with provisional parameters.** There is no hardware data yet
> (gate G8). Every number in `docs/gate_status.md` is a simulated result.

## Setup (macOS, Apple Silicon)
```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -e .
```
You also need MATLAB R2025b with Control System Toolbox. Simulink is not used yet.

## Reproduce everything
```bash
./run_all.sh            # all tests + gates G1–G7 in both languages + cross-checks (~25 min)
./run_all.sh g5 g6      # selected gates
```

## Individual entry points
| Gate | MATLAB (`cd matlab; setup_paths;`) | Python |
|---|---|---|
| Tests | `run_all_tests` | `.venv/bin/python -m pytest` |
| G1 linear model | `g1_linear_analysis; export_designs` | `python/scripts/g1_linear_analysis.py`, `export_designs.py` |
| G2 open loop | `g2_openloop` | `python/scripts/g2_openloop.py` |
| G3–G6 controller matrices | `run_control_matrix('g5')` | `python/scripts/run_control_matrix.py g5 --animate S5b:LQR-kf` |
| G7 robustness | `g7_robustness` | `python/scripts/g7_robustness.py` |
| Cross-check | – | `python/scripts/crosscheck_csv.py g5` |

## Models (see `docs/model_derivation.md`)
- **Reduced quasi-static model** (4-state). Used for linearization and controller design.
- **Full rotating-plate rolling model** (7 states, including ball spin). This is the **truth plant**
  for every simulation. It is verified to 1e-8 m against an independent inertial-frame rigid-body
  simulation.
- **Servo:** first order, τ = 40 ms, with rate limit and tilt saturation. Carriage acceleration
  enters the dynamics.

## Controllers
| ID | Description |
|---|---|
| `PID` | Per-axis pole placement, filtered-derivative velocity, anti-windup |
| `LQR-diff` | Discrete LQR (Bryson weights) using the same filtered-difference velocity as PID |
| `LQR-kf` | Discrete LQR with a steady-state Kalman filter |
| `LQI-kf` | LQR with position integrators, plus the Kalman filter |
| `LQRs-kf` | G7 mitigation: LQR and Kalman filter designed on the servo-augmented 6-state model |
| suffix `+FF` / `+FFp` | Carriage feedforward atan(ac/g) / with preview of the *planned* profile |

## Layout
- `docs/`: `model_derivation.md`, `decision_log.md`, `test_plan.md`, `gate_status.md` (results per gate)
- `config/`: `parameters.json`, trial definitions (`scenarios_g2.json`, `scenarios_ctrl.json`,
  `robustness_g7.json`) and the shared camera-noise sequence
- `matlab/`: `models/`, `controllers/`, `estimators/`, `trajectories/`, `simulations/`,
  `visualization/`, `analysis/`, `tests/`
- `python/bbp/`: the same modules in Python. `python/tests/` holds pytest; `python/scripts/` holds
  entry points
- `results/<gate>/`: figures (`*.png`), animations (`*.mp4`), metrics tables and cross-check
  reports. Trajectory CSVs and videos are regenerated, not committed

Animations are drawn only from logged solver states. Frame timestamps are asserted against the
solver time grid.
