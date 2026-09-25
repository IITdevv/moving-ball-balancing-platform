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
| `components/` | Servo screening tool and candidate template (nothing selected); datasheets and quotes to come |
| `calibration/` | Calibration procedures and fitted parameters (to come) |
| `experiments/` | Protocols P1 (friction by slip onset) and P2 (servo bench), analysis tools, data templates; one folder per dated session once tests are performed |
| `model/` | Experimental model: `exp_model.py` (pivot offset h_p, verified against the independent inertial reference), `exp_params.py` (h_p incl. surface layer, tray mass properties with the layer, provenance) |

## Branch
Prototype development continues on `prototype/development` (worktree `../bbp-prototype`), branched
from `main`. `sim-v1.0`, `main`'s simulation content and the course report are not changed here.

## Current status
- `design/stationary_tray_design_study.md`: iteration 1 (reviewed; kept unchanged as a record).
- `design/stationary_tray_layout_v2.md`: iteration 2 (provisionally approved): 40 mm horn, 5 mm acrylic
  with replaceable surface, stops ±17° (±15° usable), servo requirement 0.35 N·m at 7.6 rad/s (provisional).
- `design/pivot_mount_options.md` + `pivot_option_B_check.md`: **option B accepted** (compact fork; pivot
  offset minimised subject to manufacturability, about 10.8–11.3 mm accepted with command shaping; +SR
  mandatory unless P1 says otherwise); C is a possible later refinement.
- `components/servo_shortlist.md`: 5 screened candidates from manufacturer data.
  `components/p2_purchase_note.md`: one Feetech ST-3025-C001 and one Savöx SB-2274SG+ approved for P2
  (not yet ordered); the matched pair is bought only after P2.
- `experiments/protocols/`: P1 friction, P2 servo bench, **P3 tray flatness and stiffness**.
- `experiments/READINESS.md`: P1 ready to run now; P2 ready once parts arrive; P3 after tray assembly.
- Nothing bought, built or measured.

## Reproduce
```
.venv/bin/python prototype/design/stationary_design_calc.py   # iteration 1
.venv/bin/python prototype/design/layout_v2_calc.py           # iteration 2 layout checks and loads
.venv/bin/python prototype/design/pivot_offset_study.py       # pivot-offset consequences
.venv/bin/python prototype/design/pivot_mount_options.py      # pivot-mount alternatives
.venv/bin/python prototype/design/pivot_B_sensitivity.py      # option-B offset check
.venv/bin/python prototype/components/servo_screening.py prototype/components/servo_candidates.csv
.venv/bin/python -m pytest -q prototype                       # prototype tests (model, screening, tools)
```
- The simulation-to-hardware gate is recorded in `docs/simulation_to_hardware_checklist.md`.
