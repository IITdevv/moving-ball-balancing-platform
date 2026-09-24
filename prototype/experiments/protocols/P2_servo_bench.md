# Protocol P2: tilt-servo bench characterization under representative load (draft for review)

**Status:** procedure only. No servo has been chosen or measured.

## 1. Purpose

To measure, for each candidate servo at the supply voltage it will actually run on:
- angular response: time constant or natural frequency, overshoot, settling, latency
- speed and acceleration limits **under load**
- deadband, backlash and repeatability
- the loaded torque–speed relation

The torque–speed relation replaces the datasheet pair (stall torque, no-load speed). Those two
numbers are end points of one curve and **cannot be delivered at the same time**. A servo meets a
requirement only if the measured speed **at the required torque** exceeds the required speed.

## 2. Requirements the servo is tested against

Plate-level requirements from `sim-v1.0` are converted to the horn by the linkage
(`prototype/design/results/layout_v2/layout_v2.json`). The torque safety factor is 2.5.

| Point | 40 mm horn (provisional) | 35 mm horn (alternative) |
|---|---|---|
| A: simulated peak with +SR | 0.20 N·m at 5.7 rad/s | 0.17 N·m at 6.6 rad/s |
| **B: envelope with +SR (screening point)** | **0.35 N·m at 7.6 rad/s** | 0.31 N·m at 9.5 rad/s |
| C: simulated peak without shaping | 0.59 N·m at 7.1 rad/s | 0.52 N·m at 8.2 rad/s |
| Horn acceleration at 113 rad/s² plate (worst geometry) | 288 rad/s² | 360 rad/s² |
| Continuous (RMS) torque, shaped runs | 0.012 N·m | 0.010 N·m |
| Holding torque, ball at the rim, level | 0.026 N·m | 0.023 N·m |
| Horn travel to reach the ±17° stops | −38.1° to +38.7° | −44.6° to +45.9° |

| Response and precision | Target | Acceptable |
|---|---|---|
| Small-step time constant (plate-equivalent, first-order fit) | ≤ 40 ms | ≤ 80 ms (G7 valid) |
| Command-to-motion latency | ≤ 10 ms | Total loop latency ≤ 40 ms including camera |
| Horn deadband (plate deadband ≤ 0.1°) | ≤ 0.2° | ≤ 0.25° |
| Repeatability (return to the same command) | ≤ 0.1° horn | ≤ 0.2° |

## 3. Rig (requirements)

| Item | Requirement |
|---|---|
| Fixture | Rigid clamp holding the servo as it will be mounted; output shaft horizontal for torque tests, vertical for pure-inertia tests |
| Inertia load | Bar or disk on the horn giving I_h = 3.4 × 10⁻⁴ kg·m² for a 40 mm horn (2.6 × 10⁻⁴ for 35 mm). This is the tray plus ball-at-rim inertia, 1.52 × 10⁻³ kg·m², reflected through (l_h/a)². Example: two 67 g masses at 50 mm radius. Record the actual value |
| Torque load | Lever arm with hanging masses (via a string over the horn radius, or a lever) for steady torques 0–0.6 N·m. Offset mass for the 0.026 N·m holding case |
| Angle sensor | Independent of the servo's internal sensor: absolute magnetic encoder on the output axis (≥ 12 bit) or an IMU gyro on the load (≥ 500 Hz). Encoder preferred for deadband and repeatability |
| Timing | The microcontroller that sends commands also samples the sensor, on one clock; ≥ 1 kHz logging |
| Electrical | The planned supply; log voltage at the servo and current (shunt or current sensor); bulk capacitor near the servo |
| Temperature | Probe on the servo case |
| Safety | Guard around the load arm; soft stops beyond the test range; E-stop cutting servo power |

## 4. Tests

Each test runs at the planned supply voltage, and first at room temperature. Repeat 10 times unless
stated.

| # | Test | Command | Output |
|---|---|---|---|
| T1 | Static calibration | 1° steps over the travel, up and down | Command → angle map, gain, offset, hysteresis |
| T2 | Small steps | ±0.25°, 0.5°, 1°, 2° from several set points | Deadband (smallest step that moves), latency, rise, overshoot, settling to 0.1°, steady-state error; first- and second-order fits (τ, or ω_n and ζ) |
| T3 | Large steps | 10°, 20°, 40° with the inertia load | Maximum speed (rate limit) and acceleration under load; settling |
| T4 | Deadband and backlash | Slow triangle ±2° at 0.2°/s; then torque reversal by hand or weight with the command held | Hysteresis width; lost motion |
| T5 | Frequency response | Sine sweep 0.5–20 Hz at 1° and 3° amplitude | Magnitude and phase; bandwidth; phase lag near 5–10 rad/s (the loop crossover); fit of e^(−sL)/(τs + 1) |
| T6 | Loaded torque–speed | 40° steps against 0, 0.1, 0.2, 0.3, 0.4, 0.5 N·m | Steady slew speed at each torque → measured torque–speed curve; check points A, B, C |
| T7 | Command rate and latency | Pulse frame rates the servo accepts (50 Hz and higher if supported) | Latency distribution against update rate |
| T8 | Repeatability | Return to 5 targets from both directions, 20 times each | Standard deviation and bias |
| T9 | Endurance | 10 min of realistic horn commands, from the simulated LQR-kf+SR plate commands through the inverse kinematics, under the holding load | Temperature, current, drift of the T1 map |
| T10 | Stall behaviour (brief, supervised) | Command 2° beyond a hard stop for ≤ 2 s | Stall current and temperature rise; verifies the need for stall detection and back-off |

## 5. Analysis

- Convert horn results to plate coordinates with the linkage Jacobian at level (horn/plate = 2.125
  for 40 mm, 2.43 for 35 mm) for the experimental model. Keep horn-level results for sizing.
- A servo **passes** if:
  - the measured T6 curve lies above point B (and A)
  - the T2 time constant and T7 latency meet §2
  - the T4 deadband and T8 repeatability meet §2
  - T9 shows no thermal drift beyond the T8 repeatability

## 6. Decisions this test resolves

1. **Servo selection**, or rejection of all candidates, before CAD and purchase.
2. **Horn length:**
   - If candidates are speed-limited near point B, the 40 mm horn is kept.
   - If they are torque-limited with speed to spare, 35 mm becomes acceptable.
   - Either way, the ±17° stop check must hold. At 35 mm the transmission angle falls to 39° at the
     stops, below the 40° preference.
3. **Command shaping:**
   - Whether +SR is mandatory.
   - Its rate and acceleration limits, set from the measured capability rather than the simulated
     3 rad/s and 50 rad/s².
4. **Experimental model `exp-v0.1`:**
   - Actuator model: first- or second-order, rate and acceleration limits, deadband, latency.
   - Then rerun the robustness grid and contact study with it, and redesign LQRs-kf on the identified
     servo.
5. **Supply and interface:**
   - Supply current rating, from T3, T6 and T10.
   - Command update rate, from T7.

## 7. Data

Raw logs go to `prototype/experiments/YYYY-MM-DD_P2_servo_<id>/raw/`, unedited, with the rig
configuration (actual inertia, lever length, masses, supply voltage). Every value is labelled
*measured*.
