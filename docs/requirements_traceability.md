# Course-topic traceability (MMAE 543 topics)

This study was scoped against the MMAE 543 topic list while the author took the course. It is an
independent project and was not the project submitted for the course.

The requirements are taken from the project guide's summary of the syllabus (guide §3). All evidence
is simulation-based.

| Requirement | Where it is satisfied | Evidence |
|---|---|---|
| MIMO dynamic system, justified linearization | `docs/model_derivation.md` §2–5; report §II | 2 inputs, 2 outputs, disturbance channel E. Linearization matches finite differences to 1e-7 (tests G1) |
| Named states, inputs, outputs, parameters; A, B, C, D, E | Report Table I, Eq. (4); `config/parameters.json` | `results/g1/linear_model_*.json`, identical across languages |
| Open-/closed-loop analysis: eigenvalues, controllability, observability, stabilizability, detectability | Report §II-E; `g1_linear_analysis` | Ranks 4/4, Jordan structure, matched disturbance. Closed-loop eigenvalues in `results/designs/` |
| At least one modern state-space controller | LQR, LQI, LQR+Kalman (LQG), servo-aware LQG | Report §III. Gains = toolbox `dlqr` (test G4) |
| A second (baseline) controller | PID, pole placement with anti-windup | Report §III, Table II |
| Estimator when the full state is unavailable | Steady-state Kalman filter (4- and 6-state) | Report §V-C, Fig. 5. Gain = toolbox `kalman`; covariance consistency test |
| Performance: RMSE, peak, settling, effort, tracking, frequency plots | `python/bbp/metrics.py`; report Tables II–III, Figs. 4, 6, 7 | `results/g3`–`g6/metrics_*.csv` |
| Robustness: parameter mismatch, disturbance, noise, saturation; MIMO sensitivity | Report §V-E, Table IV, Figs. 7–8 | `results/g7/lti_*.csv` (σ(S), σ(T), margins, latency), `robust_*.csv` (120 runs) |
| Quantitative comparison on an identical plant and scenarios | `config/scenarios_ctrl.json` | Same noise sequence, limits and references for every controller |
| 6–8 page IEEE two-column paper | `report/ieee_report.pdf` (6 pages, IEEEtran) | Tables are generated from the CSVs by `make_report_figures.py` |
| Scripts, README, configuration and instructions | `README.md`, `run_all.sh`, `config/` | A clean run reproduces all gates. 124 pytest + 40 MATLAB tests |
| 8–10 min presentation with simulation demo | `report/presentation.pdf` (12 slides), `docs/presentation_script.md`, `report/demo_feedforward_comparison.mp4` | Timed to about 9 min |
| Hardware demo | Optional per the syllabus. **Out of scope**: the report is simulation-only by the author's decision | Supplementary, not part of the report: `docs/hardware_feasibility.md`, `docs/actuator_recommendation.md` |

**Guide items beyond the syllabus**

- Moving-base disturbance and feedforward (G6).
- 3D animations drawn from logged states.
- MATLAB/Python cross-verification.
- A Simulink block model (`matlab/simulink/`, matches the script engine to 7e-17 m).
- Actuator sizing.
