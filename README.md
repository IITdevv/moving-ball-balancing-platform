# Moving Ball-Balancing Platform (MMAE 543)

This project models, controls and simulates a two-axis ball-on-plate tray mounted on a belt-driven
linear carriage. MATLAB is the primary environment and Python is the independent cross-check.
Both read `config/parameters.json`.

> All parameters are **provisional** until hardware is measured. No physical data exists yet.

## Setup (macOS, Apple Silicon)
```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -e .
```
You also need MATLAB R2025b with Control System Toolbox (Simulink is optional).

## Run
```bash
.venv/bin/python -m pytest                     # Python tests
matlab -batch "cd matlab; run_all_tests"        # MATLAB tests
matlab -batch "cd matlab; setup_paths; g1_linear_analysis"
.venv/bin/python python/scripts/g1_linear_analysis.py   # prints + cross-checks against MATLAB
```

## Layout
- `docs/`: model derivation, decision log, test plan and gate status
- `config/`: shared SI parameters
- `matlab/`: models, controllers, estimators, trajectories, simulations, visualization, tests
- `python/bbp/`: the same modules in Python. `python/tests/` holds pytest; `python/scripts/` holds entry points
- `results/`: generated data and figures, each tagged with gate and case ID
