# Bench-test readiness (2026-09-24)

Branch `prototype/development`. **No test has been performed and no data exist.** "Ready" means the
procedure, data templates and analysis are prepared. The analysis scripts are verified on synthetic
data only (`tools/test_tools.py`).

| Test | Prepared (ready) | Still needed before running | Can start |
|---|---|---|---|
| **P1: friction by slip onset** (`protocols/P1_friction_slip_onset.md`) | Final procedure; rolling-vs-slipping classification from synchronised translation and rotation (one side camera); uncertainty budget; **hybrid tracking workflow (§4a)**: manual pilot validation, then the optional automated tracker `tools/p1_track.py`, with manual cross-checks; `tools/p1_analysis.py`; templates `p1_runs.csv`, `p1_track.csv` | Hinged incline board (15°–65°, lockable); digital inclinometer ≤ 0.1°; side camera ≥ 120 fps (240 preferred) with fixed exposure ≤ 1 ms; LED or clock for frame timing; ruler; diffuse light; no-spin release gate; soft catch; ≥ 2 Ø25 mm steel balls (measured); matte marker paint in a contrasting colour; surface samples on 5 mm acrylic backing (bare, matte, 1–3 replaceable sheets); thermometer/hygrometer; for the cross-check, three balls fixed under a light sled; a video-analysis program for manual pilot tracking | **Now.** Needs no servo or tray |
| **P2: loaded servo characterisation** (`protocols/P2_servo_bench.md`) | Procedure T1–T10; drum-and-mass load points (`tools/p2_load_points.py` → `templates/p2_load_points.csv`); test matrix `templates/p2_test_matrix.csv`; safety limits; `tools/p2_analysis.py` (steps, deadband, steady slew speed for torque–speed). **Logger** (`p2_logger/`): wiring and timing plan; firmware core `logger_core.h`, host-tested with simulated inputs; Teensy skeleton `p2_logger.ino` (not compiled); decoder `tools/p2_decode_log.py`. Templates `p2_runs.csv`, `p2_log.csv`, `p2_rig_config.json` | **The two servos (not ordered).** Teensy 4.1 (candidate); AS5048A SPI breakout (candidate) + diametric magnet + coaxial mount; Feetech half-duplex interface (level to be confirmed); 3.3→5 V buffer for the Savöx signal if needed; power monitor (INA2xx-class candidate) and temperature sensor (to be selected); 12 V ≥ 5 A supply; 7.4–8.4 V supply with ≥ 9 A limit; fuses; E-stop contactor; rigid fixture (vertical and horizontal shaft); metal clamping horns at 40 mm (and 35 mm); drum r = 25 mm; inertia bar (two 67 g masses at 50 mm); hanging masses 0.1–2.45 kg, string, padded catch; guard. Also: Teensy toolchain; power, temperature and Feetech-protocol drivers; a compile and bench bring-up with no servo connected | After parts arrive and the §5 checks in `p2_logger/WIRING_TIMING.md` pass |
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

## Decisions taken (2026-09-24) and their assumptions

| Decision | Assumptions | Remaining checks |
|---|---|---|
| **D1: P1 tracking = hybrid.** Manual pilot tracking validates scale, timing, centre tracking, marker unwrapping and signs. The automated tracker `tools/p1_track.py` is used only if it matches the pilot tracks (≤ 0.3 mm, ≤ 2°, identical classification). A ≥ 10 % manual cross-check of the sweep | The side camera sees the ball and the dots with enough contrast; frame timing is verifiable in view | Tracker tested on synthetic frames only. Real-video performance is unknown until the pilot clips. OpenCV is optional (`prototype/requirements-tracking.txt`), not installed, and never added to the frozen environment. ffmpeg decoding works without it |
| **D2: P2 logger = Teensy 4.1 + AS5048A SPI encoder** (candidates, not purchased or validated) | 3.3 V logic throughout; the encoder breakout's I/O stays ≤ 3.3 V; 1 kHz tick budget ≈ 0.2–0.3 ms (estimate) | Exact board and breakout; magnet and mount; on-fixture encoder calibration (non-linearity ±0.8–1.2° per datasheet vs 0.06° noise); Feetech bus level and protocol; Savöx 3.3 V input compatibility; power-monitor and temperature-sensor choice; timing verified with a scope and the loop-back pin |

## Still open

- **Ordering** (author): the two servos, the logger parts and the bench materials. Nothing ordered.
- The items in the "Remaining checks" column above.
