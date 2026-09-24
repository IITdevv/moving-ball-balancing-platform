# Integrated carriage–tray control (research branch)

Branch `research/integrated-control`, created from tag `sim-v1.0` (`39faffc`). This branch is never
merged into `main` and never changes the frozen baseline (`python/bbp`, `matlab/`, `config/`,
`results/`, `report/`).

**Results here are Python-only and not MATLAB cross-checked unless stated.**

## Status
| Step | State |
|---|---|
| Feasibility study (`integrated_control_feasibility.md`, `feasibility_calc.py`) | Approved; E2 first, E1 as reference |
| Original tests in this worktree | 124 Python + 40 MATLAB passed, unchanged |
| `python/bbp_int/carriage.py` | Planned carriage (level 0 on a profile), acceleration-commanded carriage (level 0 ideal, level 1 first-order), command limiter (a, discrete jerk, look-ahead velocity and travel guard) |
| `python/bbp_int/simulate_joint.py` | Engine with a commanded carriage; logs ac_cmd, ac, ac_meas, X_c, V_c |
| **Entry gate** | With the planned carriage the joint engine reproduces the frozen engine to ≤ 1e-12 m on 6 cases (both servo models, noise, dropouts, a t = 0⁺ failure) |
| E2 capture controllers (hierarchical B, joint LQR A) | Next |

## Run
```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -e .   # separate environment
.venv/bin/python -m pytest -q                          # frozen suite (124)
.venv/bin/python -m pytest -q python/tests_int         # research tests
.venv/bin/python research/feasibility_calc.py
```
Outputs of research scripts go to `results_int/` (ignored by git).
