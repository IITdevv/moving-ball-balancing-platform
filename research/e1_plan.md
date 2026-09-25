# E1: coordinated transport, pre-registered plan (written before any E1 run)

**Question:** during useful transport, does joint carriage–tray control
- improve balancing (ball displacement), or
- reduce tray effort,

**without** increasing transport time or violating physical constraints?

## Setup

- **Scenarios** (the `sim-v1.0` carriage moves; ball starts at rest at the centre):
  - **S4 S-curve, 2 m/s²** (primary): 0.4 m out and back, v ≤ 0.5 m/s, jerk ≤ 20 m/s³.
  - S4 S-curve, 1 m/s² (secondary).
  - S4 trapezoid, 2 m/s² (secondary).
- **Common to all runs:**
  - frozen full model, both servo models, 1 mm camera noise (shared sequence), T_s = 20 ms;
  - the same failure checks: rim, contact loss, slip at μ_s = 0.2, travel;
  - the E2c two-frame start for every controller.

**Controllers:**

| ID | Tray | Carriage |
|---|---|---|
| R1 (reference) | Frozen LQR-kf+FFp+SR: preview feedforward; shaping is mandatory for the option-B hardware | Planned profile, exactly as in `sim-v1.0` |
| R0 (context only) | Frozen LQR-kf+FFp, unshaped | Planned profile |
| J | Joint LQR (**E2 weights, not retuned**) on [x, vₓ, X_c − X_plan, V_c − V_plan], plus the same preview feedforward, with +SR on the x tilt | Planned profile plus a bounded correction d: \|d\| ≤ 0.5 m/s², discrete jerk, total \|a\| ≤ 2 m/s² and \|V\| ≤ 0.5 m/s, correction displacement guard 15 mm (total travel within ±0.22 m) |
| F | J plus the E2b predictive friction filter (μ ≤ 0.15, N/m ≥ 2) | As J |

All controllers have the same information about the planned profile.

## Metrics (per run)

- **Ball:** peak and RMS displacement.
- **Tray effort:** RMS and peak tilt, RMS tilt rate.
- **Carriage:**
  - peak carriage correction |X_c − X_plan|;
  - final carriage error;
  - peak |a_c|;
  - **lateness of each move**: arrival time minus planned end of move. Arrival means the carriage
    stays within 1 mm of the destination with |V_c| ≤ 5 mm/s until the next move.
- **Physical limits:** max μ_req, min N/m, failures.

## Primary decision rule (S4 S-curve at 2 m/s², vs R1, both servo models)

Joint control (J or F, judged separately) is **useful for transport** if all of these hold:
- (a) peak ball displacement is ≥ 20 % lower than R1, **or** RMS tilt is ≥ 20 % lower;
- (b) transport time is not increased: lateness ≤ 5 % of the move duration (58 ms) for every move,
  and final carriage error ≤ 1 mm;
- (c) max μ_req is not > 10 % higher than R1, min N/m ≥ 2 m/s², and no failures are added.

The secondary scenarios and R0 are reported, but do not enter the rule.

## Expectation stated in advance

- Preview feedforward already cancels most of the carriage disturbance (`sim-v1.0`: 5.3 mm; with
  +SR, 6.8 mm).
- During the acceleration phases, the planned profile uses the full 2 m/s², so the correction has
  almost no acceleration headroom exactly when the ball is disturbed. Corrections can act mainly in
  the jerk and cruise phases and after each move.
- A large improvement is therefore **not expected**. The result will be reported as found.
