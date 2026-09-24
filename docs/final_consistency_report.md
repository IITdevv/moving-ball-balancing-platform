# Final technical consistency report (2026-09-24)

Scope: the MMAE 543 simulation submission (`report/ieee_report.pdf`, `report/presentation.pdf`, demo
video) checked against the code and the generated results. The report stays simulation-only. The
prototype workstream is kept separately in `docs/simulation_to_hardware_checklist.md`.

## 1. Who executed what

| Check | Executed by | Result |
|---|---|---|
| Full pipeline `./run_all.sh` (all gates, report, slides, video) | Claude, 2026-09-24 15:00–15:54 | Exit 0, all comparisons PASS (section 3) |
| `./run_all.sh hw` after the pipeline fix (section 2, items 16–17) | Claude, 2026-09-24 | Exit 0; no MATLAB error; 124 + 40 tests pass ("ALL 40 MATLAB TESTS PASSED"); `full2` MATLAB files regenerated and compared |
| Python tests from the extracted review zip | ChatGPT (independent environment) | 124 passed |
| MATLAB tests | ChatGPT | Not run (no MATLAB runtime) |
| Rebuilt review zips from clean extraction | Claude | 124 Python + 40 MATLAB tests pass (section 3) |

ChatGPT's run shows the Python package works standalone. It does not cover the MATLAB/Python
comparison, which needs both languages' outputs.

## 2. Findings and resolutions

Every changed number or claim was traced to a result file first. No model, controller, parameter or
scenario was changed.

| # | Where | Finding | Evidence | Resolution |
|---|---|---|---|---|
| 1 | Report abstract, conclusion | "LQR-kf keeps pure rolling in every trial" was too broad: in the G7 grid, LQR-kf+FFp loses contact at t = 0⁺ with the 20 ms servo | `results/g7/robust_python.csv`, tau_20ms: N/m = −8.4 | Claim limited to nominal-parameter trials; the 20 ms exception stated |
| 2 | Report abstract, conclusion | "LQRs-kf is the most robust controller" overclaimed: it also fails with the 20 ms servo | same file | Now "smallest carriage-move excursion in 13 of 15 conditions" (recomputed) |
| 3 | Report §VI | "Four findings" followed by five | text | "Five findings" |
| 4 | Report §V-B | LQI t = 0⁺ failures described as the plate decelerating faster than gravity; the data show slip with contact kept | `results/stage2/contact_study.csv`: N/m 0.47–0.57, μ_req 1.39–1.78 | "Nearly unloads the contact (N/m ≈ 0.5) and demands μ_req = 1.4–1.8: slip, contact kept" |
| 5 | Slide 4 | 118 Python tests | pytest | 124 + 40 |
| 6 | `docs/presentation_script.md` | Stale: 1e-11 m, 158 tests, "every controller loses contact", overlapping times | cross-check reports | Rewritten, timed to 9:00 |
| 7 | Report §II-E | First-order servo limitation too brief | `impulse_sep_mm_s` max 117.8 (G4–G6) | Explains the instant rate jump, the exact impulse, the 118 mm/s separation jump, and that the impulsive force is not checked |
| 8 | Report §V-G | G7 used only the first-order servo; not stated | `g7_robustness.py` | Stated; the 20 ms failures attributed to its idealized step; "three lose contact, LQI slips" made exact |
| 9 | Report §VI | No statement of what physical validation needs | — | One sentence: identify the servo, measure μ_s and camera latency, then repeat the scenarios. Also the small friction margin (0.185 vs 0.2) |
| 10 | Report §II | The six models were not named together | — | Opening sentence lists: reduced, full, first-order servo, second-order servo, six-state Simulink, future prototype (not in this study) |
| 11 | Report §V-E | "PID (8 of 17)" ambiguous next to 17 total failures | contact study | "8 of its 17 trials" |
| 12 | `docs/gate_status.md` | "6-page paper" | PDF | 7 pages; slide count updated |
| 13 | Slides 5, 6, 7, 9, 10, 11 | Figure and table text 5–6 pt when projected; legend overlaps | rendered slides | `make_report_figures.py --slides` redraws the same data at 8–10 pt; three narrower slide tables generated from the same CSVs |
| 14 | Slides 2, 3, 11, 12 | Missing: why it is unstable, servo-impulse caveat, simulated vs experimental split; no video fallback | — | Added; 4 backup slides with exact video frames (captions checked against the logs) |
| 15 | Demo | Needed confirmation | ffprobe; `make_demo_video.py` asserts equality with the G6 logs to 1e-12 m | H.264, 1440×810, 7.03 s, 211 frames; labels ±40/±5 mm match 40.3/5.3 mm |
| 16 | `run_all.sh` | The Python-only `hw` step was also sent to MATLAB as a gate name, so the MATLAB batch ended with an error (after all other MATLAB work had finished, so no result was affected) | pipeline log | `hw` now runs `stage2_full2_check` in MATLAB |
| 17 | `run_all.sh` | The MATLAB side of the second-order-servo comparison (`stage2_full2_check.m`) was not in the pipeline, so that check compared against MATLAB files from the Stage 2 run | file times | Included via item 16 and rerun |

**Verified unchanged** (traced to results): 330 trajectories; 120 runs, 6 failures; 13/15; 40.3 → 14.4 →
5.3 mm; 5.8 mm with the second-order servo; 71 trials with 4 and 17 failures; 7/8 and 8/8 with shaping;
3–9 % RMSE cost; 42.1° PM, M_s 1.71, 133 ms; 26–34° for ideal-model designs; 1–8 mm (0.93–8.18)
model difference; 18 and 80 mm open-loop drift; 0.92 s to the rim; the +12.0° animation frame; the
slide statements on regulation and estimation.

## 3. Final test and reproducibility summary (actual results of this run)

| Item | Result |
|---|---|
| Python unit tests | 124 passed |
| MATLAB unit tests | 40 passed |
| G1 linear model and designs, MATLAB vs Python | 14/14 and 11/11 quantities agree |
| Trajectory cross-check (strict) | 330/330 expected trajectories PASS (G2 5, G3 6, G4 18, G5 32, G6 21, G7 120, shape1 64, shape2 64); 0 FAIL lines; max position difference 1.59e-14 m |
| Metrics tables, MATLAB vs Python | all PASS, max relative difference 4.63e-6 |
| Controller cross-check | 16 controllers × 400 samples PASS, max difference 1.83e-13 (tol 1e-12) |
| Second-order-servo cross-check | 2/2 PASS with freshly regenerated MATLAB files (max 2.64e-16 m); contact study unchanged (71 trials: 4 / 17 failures) |
| Simulink vs script engine | 6.94e-17 m position, 2.74e-16 rad tilt, 6001 steps |
| Report tables | byte-identical to the previous version (all 6) |
| Committed result files | identical text (only MATLAB PNG re-renders differ in bytes) |
| Report / slides | 7 pages / 12 main + 4 backup slides, compiled by the pipeline |
| Pipeline time | 54 min |
| Review zips | Rebuilt (MATLAB 93 files, Python 50 files, 464 KB each). From clean extraction: 124 Python tests pass (package imported from the extracted copy) and 40/40 MATLAB tests pass (paths resolved to the extracted copy) |

## 4. Remaining issues, classified

**Must correct before submission:** none open. Items 1–17 are resolved.

**Documented as limitations (in the report):**
- All physical parameters are nominal; μ_s = 0.2 is assumed, and valid runs reach μ_req = 0.185.
- First-order servo: instant rate jumps are impulses the contact check cannot assess. The second-order
  variant bounds this for G4–G6 only.
- The G7 grid uses only the first-order servo; its 20 ms failures reflect the idealized step response.
- A pure-rolling violation ends the run; slip is not simulated. No rolling resistance, backlash, camera
  distortion or belt compliance.
- One weighting per design (not equal bandwidth); steady-state LQR and Kalman gains.
- Simulink covers one stationary, noise-free, unsaturated case with the six-state model.

**Appropriate for future research:** disk-margin analysis; repeating G7 with the second-order servo;
a slip-dynamics model; gain scheduling or shaping for large initial offsets; a servo-aware design on an
identified servo model.

**Relevant only to the physical prototype:** servo identification (τ or ω_n, rate and acceleration
limits, deadband); μ_s measurement; camera noise, latency and calibration; linkage kinematics,
backlash and horn-to-plate calibration; carriage tracking of the planned profile and a_c measurement.

## 5. Is the current treatment adequate for a simulation project?

| Topic | Treatment | Adequate? |
|---|---|---|
| Pure rolling | Assumed in the dynamics, then checked every 1 ms (N > 0, μ_req ≤ μ_s, including t = 0⁺); violations end the run and are reported, never hidden | Yes. It shows where the assumption fails without claiming to model slip |
| Servo dynamics | First order for all results, with its impulse limitation stated; a bounded-acceleration variant for sensitivity; validity labels record which results hold under both | Yes, as long as the servo is named as the dominant uncertainty, which it is |
| Camera | 50 Hz, Gaussian noise (1 mm nominal, 2 and 4 mm tested), dropped frames, 1–3 samples of latency | Yes for a simulation; distortion and calibration are prototype items |
| Mechanical kinematics | Dynamics driven by plate tilt directly; the linkage is only drawn in the animation (labelled schematic) | Yes. The linkage changes the actuator mapping, not the ball dynamics, and is outside the report |

## 6. Gate decision

See `docs/simulation_to_hardware_checklist.md` §A. **All seven criteria are met as of 2026-09-24.** The
simulation is verified for its stated assumptions and scenarios, the pipeline runs end to end, and the
remaining limitations are documented. The simulation should be frozen at this version and used as the
reference model; physical implementation should begin with the stationary two-axis tray.
