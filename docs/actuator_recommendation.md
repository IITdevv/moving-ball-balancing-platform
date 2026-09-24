# Actuation recommendation: two motors (gimbal) vs three motors (3-RRS)

**Recommendation: keep two actuators on a two-axis gimbal with at least ±15° of mechanical tilt.
Do not move to a three-actuator platform for this project.**

> **Scope:** this note establishes *kinematic* sufficiency. The Stage 5 sizing in
> `docs/hardware_feasibility.md` supersedes the rough torque estimate below. With assumed masses,
> servo torque ≥ 0.17 N·m with command shaping (≥ 0.52 N·m without), rods ≤ 6 N, transmission
> angles 47–125°, and no interference. It is still provisional until the servo and μ_s are measured.

## Where the "tilt problem" came from
The G7 robustness grid included a *what-if* tilt limit of 8°. Holding the ball still under a
carriage acceleration a_c needs the plate tilted by tan α = a_c/g (model_derivation §3):
atan(2/9.81) = 11.5° for the 2 m/s² profile. So with an 8° limit, *no* controller can cancel the
disturbance.

At the nominal ±15° design the problem does not occur.

## Evidence (tilt-limit sweep, `python/scripts/actuator_sizing.py`, `results/sizing/`)

The sweep uses the full-model truth plant and a 1 mm camera noise. It runs the S-curve carriage
move, with the tilt limit known to both the controller and the plant.

| a_max | Tilt limit | LQRs-kf+FFp peak / RMSE | LQR-kf+FFp peak / RMSE | Tilt actually used | Saturation |
|---|---|---|---|---|---|
| 2 m/s² | 8° | 16.6 / 7.0 mm | 19.7 / 7.2 mm | 8° (saturated) | 1.1–1.2 s |
| 2 m/s² | 12° | 2.6 / 1.0 mm | 5.6 / 2.0 mm | 11.8–11.9° | 0.28 s |
| 2 m/s² | **15°** | **2.7 / 1.0 mm** | **5.3 / 2.0 mm** | 12.3–12.9° | **0** |
| 2 m/s² | 20° | 2.7 / 1.0 mm | 5.3 / 2.0 mm | 12.3–12.9° | 0 |
| 1 m/s² | 8° | 1.7 / 0.7 mm | 2.8 / 1.1 mm | 5.9–6.3° | 0 |

- Beyond about 13°, more tilt range gives **no** benefit at 2 m/s².
- At 1 m/s², even 8° is ample.
- The largest acceleration ±15° can cancel is g·tan 15° = 2.63 m/s². The remaining headroom
  (15° − 11.5° = 3.5°) is used by feedback.

**Servo requirements** (simulated peaks, nominal 15° design, preview feedforward):
- tilt rate about 2.3–2.7 rad/s
- tilt angular acceleration about 70–80 rad/s²

The acceleration figure uses a Ts-window central difference of the idealized first-order servo, so
treat it as an order of magnitude.

**Rough torque estimate** (assumed values, *not measured*):
- Tilting assembly inertia J ≈ 1.5×10⁻³ kg·m². That is a 0.25 kg, 0.2 m plate plus the gimbal frame.
- Torque ≈ J·α̈ + ball offset load + carriage inertial load ≈ 0.12 + 0.055 + 0.01 ≈ 0.2 N·m.
- That fits a standard metal-gear hobby servo. Measure the real inertia before buying.

## Why not three actuators?
| Aspect | 2-axis gimbal (2 motors) | 3-RRS parallel platform (3 motors) |
|---|---|---|
| DOF needed by the ball task | 2 (roll, pitch) | Provides 3 (roll, pitch, heave). Heave is **useless** here |
| Tilt range | Set by the gimbal stops, easily ±15–20° | Set by linkage geometry, typically similar. Not larger by default |
| Model / control | Each motor maps directly to α or β, as in this project's model | Needs inverse kinematics, and every motor affects both tilts. The model, calibration and tests would need redoing |
| Servo count, power, cost | 2 | 3 (+50 %) |
| Stiffness, backlash | Serial gimbal: backlash can accumulate | Parallel: stiffer, motors on the base |
| Moving mass on the carriage | Similar | Similar |

A three-actuator platform solves a stiffness/backlash problem, not a tilt-range problem. It would
add inverse kinematics, one more servo and a re-derived model, with no benefit to the course's
MIMO control objectives. Revisit it only if prototype tests (G8) show gimbal backlash that the
estimator cannot tolerate.

## Mechanism used in the animations
- A passive universal joint sits on a centre post. It carries the plate and defines the gimbal
  axes, R = R_Y(α)R_x(−β).
- Two servos on the carriage deck drive push-rods attached 85 mm from the centre, under the +x and
  +y edges. Horn length is 35 mm and rod length 80 mm (`config/parameters.json` → `mechanism`,
  provisional).
- The horn angles come from inverse kinematics with rigid rods (`python/bbp/mechanism.py`,
  `matlab/visualization/bbp_linkage.m`, tested). ±15° of plate tilt needs about ±39° of horn rotation.
- The simulated actuator states are still the plate tilts. The linkage only maps them to servo angles.

## Design rules adopted
1. Mechanical tilt range **≥ ±15°** on both axes.
2. Carriage acceleration **≤ 2 m/s²**. Use S-curve (jerk-limited) profiles, not trapezoids (G2/G6).
3. Servo: **≥ 3 rad/s** loaded speed, identified time constant ≤ 40 ms, sensed or calibrated angle.
4. If the servo is slower than about 80 ms, reduce a_max (G7 shows the degradation).
