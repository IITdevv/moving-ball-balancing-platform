# Prototype workspace (physical ball-balancing platform)

This folder is the **physical-prototype workstream**. It is separate from the MMAE 543 simulation
submission (`report/`, `docs/`), which stays simulation-only.

## Rules
1. **The simulation baseline is frozen** at git tag `sim-v1.0` (`39faffc`). Code here may import
   `python/bbp` and read `config/` and `results/`, but never edits them.
2. **Measured values never overwrite assumptions.** They go into a versioned experimental model in
   `model/` (`exp-v0.0` = the baseline with no changes).
3. **Raw data is kept unedited** in `experiments/`. Every number is labelled measured, identified,
   simulated or assumed.
4. **No hardware result is claimed until it has been measured.** Planned stages are future work.
5. Stationary balancing must work reliably before any carriage work starts.

## Layout
| Folder | Contents |
|---|---|
| `design/` | Engineering design studies and their calculation scripts (`stationary_design_calc.py` → `design/results/`) |
| `components/` | Selected parts, datasheets, quotes (to come) |
| `calibration/` | Calibration procedures and fitted parameters (to come) |
| `experiments/protocols/` | Bench-test procedures: P1 friction by slip onset, P2 servo characterization |
| `experiments/` | Raw data and analysis, one folder per dated experiment (to come) |
| `model/` | Experimental model: `exp_model.py` (pivot offset h_p, verified against the independent inertial reference; `pytest -q prototype/model`); parameter overrides with provenance (to come) |

## Current status
- `design/stationary_tray_design_study.md`: iteration 1 (reviewed; kept unchanged as a record).
- `design/stationary_tray_layout_v2.md`: iteration 2 for design review: 40 mm horn, 5 mm acrylic,
  pivot-offset target h_p ≤ 10 mm, stops ±17°, servo criteria, bench-test protocols.
- Nothing bought, built or measured.

## Reproduce
```
.venv/bin/python prototype/design/stationary_design_calc.py   # iteration 1
.venv/bin/python prototype/design/layout_v2_calc.py           # iteration 2 layout checks and loads
.venv/bin/python prototype/design/pivot_offset_study.py       # pivot-offset consequences
.venv/bin/python -m pytest -q prototype/model                 # experimental-model tests
```
- The simulation-to-hardware gate is recorded in `docs/simulation_to_hardware_checklist.md`.
