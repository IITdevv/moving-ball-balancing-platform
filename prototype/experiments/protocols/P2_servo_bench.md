# Protocol P2: loaded characterisation of the two candidate tilt servos

**Status:** prepared for review, 2026-09-24. **Not yet performed; nothing ordered or measured.**
- **Units under test:** one Feetech ST-3025-C001 and one Savöx SB-2274SG+, approved for comparative
  characterisation (`components/p2_purchase_note.md`).
- The matched pair for the tray is chosen only from these results.

**Rule:** datasheet stall torque and no-load speed are the two end points of one curve. They are
never used as capability at the same time. The loaded torque–speed relation, response, deadband,
backlash, repeatability and thermal behaviour are **measured** here.

## 1. Requirements the servo is tested against (provisional, from simulation)

Requirement points for the 40 mm horn (`design/results/layout_v2/layout_v2.json`; torque × 2.5).
Torque and speed must be available **at the same time**:

| Point | Torque at the horn | Speed at that torque |
|---|---|---|
| A: simulated peak with shaping | 0.20 N·m | ≥ 5.7 rad/s |
| **B: screening point** | **0.35 N·m** | **≥ 7.6 rad/s** |
| C: without shaping (informative) | 0.59 N·m | ≥ 7.1 rad/s |

| Response and precision (horn) | Target | Acceptable |
|---|---|---|
| Small-step time constant (first-order fit) | ≤ 40 ms | ≤ 80 ms |
| Command-to-motion latency | ≤ 10 ms | loop total ≤ 40 ms including the camera |
| Deadband | ≤ 0.2° | ≤ 0.25° (plate ≤ 0.1°) |
| Backlash (lost motion on torque reversal) | ≤ 0.2° | ≤ 0.25° |
| Repeatability (1σ, return to a command) | ≤ 0.1° | ≤ 0.2° |
| Thermal (10 min duty profile, §5 T9) | no map drift beyond the repeatability; case temperature below the stop limit | — |
| Horn travel | ≥ ±45° usable (the stops need ±38.7°) | — |

## 2. Fixture

| Element | Requirement |
|---|---|
| Base | Rigid plate; servo clamped by its own mounting flanges as on the tray. Two configurations: **(i) output shaft vertical**, for pure inertia (no gravity torque); **(ii) output shaft horizontal**, for the drum-and-mass torque tests |
| Output coupling | Metal clamping horn with the rod hole at 40 mm (and 35 mm), plus an **output drum of radius r_d = 25 mm** fixed to the horn, coaxial with the output |
| Inertia bar (response tests) | I_h = 3.4 × 10⁻⁴ kg·m², the tray plus ball at the rim reflected through the 40 mm horn: two 67 g masses at 50 mm (2.6 × 10⁻⁴ for a 35 mm horn: 52 g each). Measure the actual inertia (e.g. by pendulum period) |
| Torque load | String wound on the drum, hanging mass below, giving a **constant torque τ = m g r_d at every angle**. Masses in the table in §3. Lifting direction = motoring; lowering = regenerative |
| Angle sensor, independent of the servo | Absolute magnetic encoder (≥ 12 bit) on the output axis, via a shaft extension or a magnet on the drum; an IMU gyro ≥ 500 Hz is an alternative for rate |
| Hard stops | Fixture stops at ±60° (beyond the test range); padded catch under the hanging mass, drop height ≤ 50 mm |

## 3. Load points (`tools/p2_load_points.py` → `templates/p2_load_points.csv`)

| Torque [N·m] | 0 | 0.10 | 0.20 (A) | 0.30 | **0.35 (B)** | 0.45 | 0.60 (C) |
|---|---|---|---|---|---|---|---|
| Hanging mass at r_d = 25 mm [kg] | 0 | 0.41 | 0.82 | 1.22 | **1.43** | 1.84 | 2.45 |
| Added inertia m r_d² [10⁻⁴ kg·m²] | 0 | 2.6 | 5.1 | 7.7 | 8.9 | 11.5 | 15.3 |

- The hanging mass adds inertia comparable to or larger than the tray's reflected inertia. Speed is
  therefore read from the **steady slew phase** (central part of an 80° move, which lifts the mass
  35 mm). Acceleration and response come from the inertia-bar tests.
- Stop the sweep for a servo at the first load where it cannot complete the move, or where a
  safety limit (§4) trips.

## 4. Safety limits

| Limit | Value |
|---|---|
| Bench supply current limit | Feetech 12 V: 5 A. Savöx 7.4 / 8.4 V: 9 A. A fuse in each supply line; separate logic supply |
| Case temperature stop | 60 °C (conservative choice, not a manufacturer rating). Pause until below 40 °C |
| Stall | Only in T10, ≤ 2 s, supervised, at most 3 times with cool-down |
| Hanging mass | ≤ 2.5 kg; padded catch; string and knot rated ≥ 5× the load; nobody's hands under the mass |
| Moving parts | Guard around the drum and the inertia bar; eye protection when a load is attached |
| Emergency stop | Hard-wired, cutting servo power only (logging continues) |
| Command limits in firmware | ±50° of travel; the move sequence is aborted on encoder disagreement > 5° from the command after 0.5 s |

## 5. Tests (per servo; the operating voltage is recorded, Savöx at both 7.4 and 8.4 V)

| # | Configuration | Command | Repeats | Output |
|---|---|---|---|---|
| T1 static map | inertia bar | 1° steps over ±45°, up and down | 2 | command → angle map, gain, offset, hysteresis |
| T2 small steps | inertia bar | ±0.25, 0.5, 1, 2° at 0°, ±20° | 10 | deadband, latency, τ (and ω_n, ζ), overshoot, settling to 0.1°, steady-state error |
| T3 large steps | inertia bar | 10, 20, 40° | 10 | maximum speed and acceleration with the reflected inertia; settling |
| T4 deadband/backlash | inertia bar, then drum with 0.10 N·m reversed | slow triangle ±2° at 0.2°/s; hold command, reverse load | 5 | hysteresis width; lost motion under torque reversal |
| T5 frequency response | inertia bar | sine sweep 0.5–20 Hz at 1° and 3° | 3 | magnitude and phase; phase lag at 5–10 rad/s |
| **T6 loaded torque–speed** | drum + mass, each load point of §3 | 80° moves lifting (motoring) and lowering | 5 per load and direction | **steady slew speed at each torque**: the measured curve, compared with A, B, C |
| T7 update rate and latency | inertia bar | command frames at the rates each servo accepts (Feetech bus rate; Savöx PWM frame rates, starting at 50 Hz) | 50 steps | latency distribution against update rate |
| T8 repeatability | inertia bar | return to 5 targets from both directions | 20 | 1σ and bias |
| T9 thermal/endurance | drum 0.026 N·m (ball-at-rim holding) + simulated command profile | 10 min of LQR-kf+SR horn commands (from simulation) | 1 | case temperature, current, drift of the T1 map |
| T10 stall (supervised) | drum at the highest completed load | command 5° past the load's capability, ≤ 2 s | ≤ 3 | stall current and temperature rise |

## 6. Interfaces (as far as the manufacturers publish)

- **Feetech ST-3025-C001:**
  - Half-duplex asynchronous serial, 38.4 kbps–1 Mbps.
  - 12-bit position (0–4095 over 360°) with read-back of load, position, speed, input voltage,
    current and temperature (manufacturer page).
  - Needs a USB-to-half-duplex-TTL adapter.
  - Its read-back is logged, but the **independent encoder is the reference**.
- **Savöx SB-2274SG+:**
  - PWM, no feedback.
  - Pulse range and accepted frame rates are **not published**. T1 maps pulse to angle, and T7
    measures the rates.
  - Start at 50 Hz and 1000–2000 µs; widen only within the measured safe travel.

## 7. Analysis (`tools/p2_analysis.py`)

- **Steps:** latency, first-order fit (delay L, time constant τ, gain), overshoot, settling, steady
  error, peak speed.
- **Deadband:** the smallest step that moved and the largest that did not.
- **T6:** the steady slew speed is a straight-line fit of angle over the 20–80 % part of each 80° move,
  median over repeats, giving torque–speed points.
- Checked on **synthetic** data only (`tools/test_tools.py`).
- **A servo passes** if:
  - the measured T6 speed at 0.35 N·m is ≥ 7.6 rad/s (point B), and A also holds;
  - T2, T4, T7 and T8 meet §1;
  - T9 shows no drift.

## 8. Decisions this resolves

1. **Which architecture** (bus servo with feedback vs PWM) to buy as the **matched pair**, or neither.
2. Horn length: 40 mm is kept if a candidate is speed-limited near B. 35 mm is reconsidered only if a
   candidate has speed to spare, and it still has the stop-margin issue at ±17°.
3. **Command-shaping limits:** rate and acceleration set from the measured capability.
4. **Experimental actuator model `exp-v0.1`:** time constant or (ω_n, ζ), rate and acceleration
   limits, deadband, latency. Then rerun the robustness grid and contact study on the experimental
   branch.
5. **Supply ratings and command interface** for the tray.

**Data:** `prototype/experiments/YYYY-MM-DD_P2_<servo>/raw/` holds unedited logs (template
`templates/p2_log.csv`), `runs.csv`, `rig_config.json` and the test matrix
(`templates/p2_test_matrix.csv`). Every value is labelled *measured*.
