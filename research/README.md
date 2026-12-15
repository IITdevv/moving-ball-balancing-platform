# Integrated carriage–tray control (research branch)

Branch `research/integrated-control`, created from tag `sim-v1.0` (`f7e7721`). This branch is never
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
| `python/bbp_int/controllers_joint.py` | Hierarchical planner (B) around the frozen tray controller; joint LQR (A) on [x, vx, Xc, Vc] with (alpha, a_c); both tell the frozen estimator the applied commands |
| **E2 capture** (`e2_results.md`) | Joint LQR+SR captures 0.10–0.50 m/s under both servo models (tilt-only: 0.10–0.40 / 0.15–0.35) and settles faster, but raises max friction demand (0.144 vs 0.077; 0.178 vs 0.145). **Mixed against the pre-set rule**; hierarchical planner not robust |
| E2c/E2b plan (`e2c_e2b_plan.md`) | Pre-registered before running (commit `ef718c2`) |
| **E2c** (`e2c_results.md`) | Fair two-frame start: tilt-only 0.60 / 0.55 m/s, joint LQR+SR 0.75 / 0.75; the coordinated advantage remains in full; A still **mixed** (friction criterion met only with the 2nd-order servo) |
| **E2b** (`e2b_results.md`) | Friction-aware filter (μ ≤ 0.15, N/m ≥ 2): identical to the joint LQR (filter active on ≤ 0.5 % of 20 ms control decisions) because the unconstrained joint LQR already stays within budget after a fair start; **mixed** under the unchanged rule. The remaining friction difference is the physical price of extra deceleration |
| **E2d** (`e2d_results.md`) | Mapping only. The one-step change-scaling filter does **not enforce** limits below about 0.14: realised peak μ 0.138–0.146 for μ_limit 0.08–0.15, envelope flat at 0.75 m/s. The intended map was not produced; a horizon (viability) constraint is needed (E2e, not run) |
| **E1** (`e1_results.md`) | Coordinated transport **not useful** as tested: joint control raised peak ball displacement (+5–8 %), cut RMS tilt only 5–6 %, and finished moves 1.4–2.8 s late (slow return of the carriage correction with the untuned E2 weights; no headroom in a full-authority plan). The `sim-v1.0` transport architecture remains preferred |
| Next (not started) | E2e horizon-constrained friction map; transport-specific joint design (plan headroom, tracking weights), each pre-registered |

## Run
```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -e .   # separate environment
.venv/bin/python -m pytest -q                          # frozen suite (124)
.venv/bin/python -m pytest -q python/tests_int         # research tests
.venv/bin/python research/feasibility_calc.py
```
Outputs of research scripts go to `results_int/` (ignored by git).
