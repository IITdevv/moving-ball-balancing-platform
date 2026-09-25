# Bench-test readiness (2026-09-24)

Branch `prototype/development`. **No test has been performed and no data exist.** "Ready" means the
procedure, data templates and analysis are prepared. The analysis scripts are verified on synthetic
data only (`tools/test_tools.py`).

| Test | Prepared (ready) | Still needed before running | Can start |
|---|---|---|---|
| **P1: friction by slip onset** (`protocols/P1_friction_slip_onset.md`) | Final procedure; rolling-vs-slipping classification from synchronised translation and rotation (one side camera); uncertainty budget; `tools/p1_analysis.py`; templates `p1_runs.csv`, `p1_track.csv` | Hinged incline board (15°–65°, lockable); digital inclinometer ≤ 0.1°; side camera ≥ 120 fps (240 preferred) with fixed exposure ≤ 1 ms; LED or clock for frame timing; ruler; diffuse light; no-spin release gate; soft catch; ≥ 2 Ø25 mm steel balls (measured); matte marker paint; surface samples on 5 mm acrylic backing (bare, matte, 1–3 replaceable sheets); thermometer/hygrometer; for the cross-check, three balls fixed under a light sled. **Decision D1:** tracking tool | **Now.** Needs no servo or tray |
| **P2: loaded servo characterisation** (`protocols/P2_servo_bench.md`) | Procedure T1–T10; drum-and-mass load points (`tools/p2_load_points.py` → `templates/p2_load_points.csv`); test matrix `templates/p2_test_matrix.csv`; safety limits; `tools/p2_analysis.py` (steps, deadband, steady slew speed for torque–speed); templates `p2_runs.csv`, `p2_log.csv`, `p2_rig_config.json` | **The two servos (not ordered)**. Feetech half-duplex TTL adapter; 12 V ≥ 5 A supply; 7.4–8.4 V supply with ≥ 9 A limit; fuses; E-stop; microcontroller with timer PWM, serial and ≥ 1 kHz logging; absolute magnetic encoder ≥ 12 bit with output-axis mount; current sensing; case-temperature probe; rigid fixture (vertical and horizontal shaft); metal clamping horns at 40 mm (and 35 mm) matching each output; drum r = 25 mm; inertia bar (two 67 g masses at 50 mm); hanging masses 0.1–2.45 kg, string, padded catch; guard. **Logging firmware (not written yet)**. **Decision D2:** microcontroller and encoder | After parts arrive |
| **P3: tray flatness and stiffness** (`protocols/P3_tray_stiffness_flatness.md`) | Procedure; rigid tilt vs plate bending; `tools/p3_analysis.py`; template `p3_readings.csv` | The **assembled stationary tray** (option B pivot, rods, the selected servos, 5 mm acrylic with the chosen surface); dial indicator 0.01 mm; indicator stand fixed to the base; 5 × 5 grid overlay; weights | After servo selection (P2) and tray assembly |

## Design assumptions these tests work against (documented separately from `sim-v1.0`)

| Assumption | Status | Document |
|---|---|---|
| Pivot option B, compact fork, pivot offset minimised (≈ 10.8–11.3 mm accepted with command shaping) | Accepted | `design/pivot_option_B_check.md`, `design/pivot_mount_options.md` |
| Command shaping mandatory for option B | Until P1 shows μ_s ≥ 0.28 (provisional target) | `design/pivot_option_B_check.md` |
| 40 mm horn (35 mm alternative) | Provisional | `design/stationary_tray_layout_v2.md` |
| Servo requirement 0.35 N·m at 7.6 rad/s simultaneously (point B) | Provisional engineering requirement | `components/servo_shortlist.md` |
| 5 mm acrylic tray with a replaceable contact surface | Provisional | `design/stationary_tray_layout_v2.md` §6 |
| μ_s = 0.2 in all simulations | **Assumed**; replaced only by P1 data in a versioned experimental model | `model/exp_params.py` |

## Next decisions the measurements will resolve

| From | Decision |
|---|---|
| P1 | Tray surface; whether command shaping stays mandatory; surface thickness for h_p; whether marked balls are usable |
| P2 | Which servo architecture to buy as the matched pair (or neither); shaping limits; experimental actuator model; supply and interface |
| P3 | Whether the plate must be stiffened before controller tuning; flatness bias and compliance for the experimental model |

## Open decisions needed from the author before running

- **D1 (P1):** the video tracking method. Either manual point tracking in a video-analysis program, or
  a small script written against the first recorded clip (it may need an image-processing library
  not yet installed).
- **D2 (P2):** the microcontroller/logging platform and the encoder. Once chosen, the logging firmware
  and the exact wiring/timing plan can be written.
- **Ordering** of the two servos and the bench parts: done by the author, subject to price and
  availability. Nothing has been ordered.
