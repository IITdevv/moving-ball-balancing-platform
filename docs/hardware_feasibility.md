# Hardware feasibility and prototype plan (Stage 5)

**Status:** requirements derived from verified simulations and **assumed** masses and geometry.
No parts have been selected or measured. Every number here is a *requirement*, not a manufacturer
specification, and must be rechecked once real components are chosen and characterized.

Sources:
- Calculations: `python/bbp/hardware.py` (tested in `python/tests/test_stage5_hardware.py`) and
  `python/scripts/hardware_sizing.py`.
- Outputs: `results/stage5/hardware_summary.json`, `servo_loads.csv`, `linkage_workspace.csv`,
  `servo_loads.png`.
- The sizing module is Python only. The linkage inverse kinematics it uses is implemented and
  cross-checked in both languages.

## 1. Assumed physical parameters (`config/parameters.json` → `hardware`)

| Item | Assumed value | Consequence |
|---|---|---|
| Tray | 200 × 200 × 5 mm acrylic, 12 mm rim, +30 g joint yoke | Mass 0.302 kg. Inertia about each tilt axis 1.03e-3 kg·m². CoM 1.3 mm below the pivot |
| Ball | Solid steel, Ø25 mm, 64.2 g | γ = 5/7. Rolling inertia (2/5)mr² |
| Linkage | Push-rods 85 mm from the centre, 35 mm horns, 80 mm rods, passive centre U-joint | Plate/horn ratio 0.412 at level |
| Moving carriage mass | 1.0 kg | Belt sizing |
| Friction coefficient | μ_s = 0.2, **provisional** | Rolling-feasibility flags (Stage 2) |

## 2. Linkage kinematics over the full ±15° × ±15° workspace (31 × 31 grid)

| Check | Result | Criterion |
|---|---|---|
| Reachable | All 961 configurations | Rods keep a constant length (tested to 1e-12) |
| Servo horn travel | ±39.3° | Within ±90° servo travel, with margin |
| Transmission angle (horn–rod) | 47°–125° (90° at level) | 40°–140°: away from toggle |
| Jacobian condition number | ≤ 1.34 | No near-singular configuration |
| Rod–rod clearance | ≥ 109 mm | No interference |
| Rod–post clearance | ≥ 77 mm | No interference |
| Horn tip above deck | ≥ 18 mm | No collision with the carriage |

The body envelopes of the servos and the U-joint yoke are **not** modelled; check them in CAD.

## 3. Servo and linkage loads (dynamic, from simulation)

**Method.** For every sample of the 64 `shape2` trials (8 noisy scenarios × 8 controllers,
second-order servo):
1. The moment the tray needs about the pivot is computed. It includes the tray inertia (with the
   gyroscopic term), the tray weight and carriage inertial force at the CoM, and the ball's contact
   force (recovered from the full model) at the contact point.
2. It is mapped to servo torques by virtual work, τ = Jᵀ·[M·Y, −M·x_T], with J = ∂(α, β)/∂(θx, θy).
   Tests verify power balance to 1e-6, the static lever arm and the pure-inertia limit.
3. Push-rod force = τ / (l_h · sin(transmission angle)).

The first-order servo can't be used here: its instantaneous rate jumps imply unbounded angular
acceleration.

| Controller | Valid runs | Peak servo torque [N·m] | Peak horn speed [rad/s] | Peak tilt accel [rad/s²] | Peak rod force [N] |
|---|---|---|---|---|---|
| PID | 1/8 | 0.225 | 9.2 | 405 | 6.4 |
| PID+SR | 7/8 | 0.074 | 6.6 | 138 | 2.1 |
| LQR-diff | 3/8 | 0.208 | 8.4 | 372 | 5.9 |
| LQR-diff+SR | 8/8 | 0.069 | 6.6 | 133 | 2.0 |
| LQR-kf | 8/8 | 0.208 | 8.2 | 372 | 5.9 |
| LQR-kf+SR | 8/8 | 0.069 | 4.9 | 113 | 2.0 |
| LQR-kf+FFp | 8/8 | 0.208 | 8.2 | 372 | 5.9 |
| **LQR-kf+FFp+SR** | 8/8 | **0.069** | **5.6** | **113** | **2.0** |

**Derived requirements (safety factor 2.5 on torque):**
- **Without shaping:** servo torque ≥ 0.52 N·m, horn speed ≥ 8.2 rad/s (loaded).
- **With command shaping (recommended):** servo torque ≥ 0.17 N·m, horn speed ≥ 6.6 rad/s (loaded).
- **Supports:** the U-joint plus rods carry at most 5.0 N resultant. The tray weight is 3.0 N.
- **Static part:** a ball at the rim needs only (l_h/a)·m·g·0.0875 = 0.023 N·m. Dynamics dominate
  the torque, which is why command shaping (bounded tilt acceleration) matters.

**Caveats:**
1. Torque scales with the tilt acceleration the servo model allows (ωn = 50 rad/s). These are the
   torques *for a servo that fast*. Identify the real servo (step response, rate and acceleration
   limits under load), then rerun `hardware_sizing.py`.
2. The simulation's servo parameters (τ = 40 ms, 8 rad/s rate limit) are expressed in **plate-tilt**
   coordinates. At the horn, speeds are about 2.4× larger (1/0.412). An 8 rad/s plate-rate limit
   would need about 19 rad/s at the horn. The rate limit should be restated in horn space once the
   servo is known. With shaping, the plate needs ≤ 3 rad/s, i.e. ≤ 7.3 rad/s at the horn.
3. The rods are treated as massless and rigid, and the joints as frictionless. Add margin for
   backlash and joint friction.

## 4. Contact and friction (from Stages 2–3)
- **Friction needed for pure rolling (valid runs):** μ_req ≤ 0.185 over all gates. On the moving
  carriage it is ≤ 0.077.
- **Worst valid normal load:** N/m ≥ 1.9 m/s² (second-order servo, `shape2`).
- **LQR-kf+FFp+SR:** μ_req ≤ 0.044 and N/m ≥ 6.4 m/s² with the first-order servo (`shape1`).

**Measure μ_s before building controllers around it (slip-onset test):**
1. Roll the ball down a static tray of the chosen surface at increasing incline θ.
2. While it rolls without slipping, its acceleration is (5/7)·g·sin θ (camera or timing gates). Slip
   starts when the acceleration departs from this line.
3. Pure rolling needs μ ≥ (2/7)·tan θ, so μ_s ≈ (2/7)·tan θ_slip.
4. Repeat at least 5 times per surface. Report the mean and spread. Use the lower bound in `contact.mu_s`.

If μ_s < 0.2, rerun `contact_study.py` and `validity_table.py` with the measured value.

## 5. Carriage and belt (assumed 1.0 kg moving mass)

| Quantity | Requirement |
|---|---|
| Belt force | 4.0 N (m·a_max + 2 N rail friction) |
| Pulley torque (r = 6.37 mm) | 0.025 N·m plus rotor inertia and a 2× margin |
| Pulley speed at 0.5 m/s | 750 rpm |
| Mechanical power | 2 W |
| Profile | Jerk-limited S-curve (j_max = 20 m/s³) |
| Travel | 0.5 m physical, software limit ±0.22 m |

The G7 grid tolerates a ±20 % error in a_c. The feedforward uses the *planned* profile, so the
carriage must follow it within that band: use closed-loop position control or verified stepping.
The carriage acceleration used by the Kalman filter should come from the planned profile or a
calibrated encoder or IMU, with timestamps.

## 6. Camera and timing

| Quantity | Requirement |
|---|---|
| Frame rate | 50 Hz, the design sample time |
| Position noise | σ ≤ 1 mm. With 0.3 px centroid noise, ≤ 3.3 mm per pixel |
| Pixels across the field of view | ≥ 90 (carriage-mounted camera, 0.30 m FOV). A fixed overhead camera covering the whole travel (≈ 0.7 m) needs ≥ 210 |
| Exposure | ≤ 1 ms preferred. 2 ms gives 0.7 mm blur at 0.35 m/s |
| Total latency (exposure → command) | ≤ 20 ms (one sample). LQR-kf remains stable up to 3 samples, but its margins shrink (Stage G7) |
| Calibration | Pixel-to-tray homography, re-checked with the tray tilted (a camera on the carriage sees the tray tilt) |

A carriage-mounted camera measures the tray-relative position directly. A fixed camera must
subtract X_c and correct for tray tilt.

## 7. Safety design (required before any powered test)
1. **Mechanical tilt stops** at ±17°, beyond the ±15° command limit.
2. **Carriage hard end stops**, plus software limits at ±0.22 m.
3. **Emergency stop** cutting servo and belt-motor power (hardware-wired).
4. **Watchdog:** after 10 missing camera frames (200 ms), level the tray and decelerate the carriage
   at a_max. Ten frames is the dropout length tested in S5b.
5. **Ball-loss detection** at |x| or |y| > 80 mm (5 mm inside the rim limit): level the tray and
   stop the carriage.
6. **Conservative initial limits:** command shaping on, tilt ±8°, a_max ≤ 0.5 m/s².

## 8. Staged prototype roadmap (each stage has an acceptance test before the next)

| # | Stage | Acceptance |
|---|---|---|
| 1 | Build the stationary tray, U-joint and linkage | All ±15° corners reachable. Rods do not bind. Measured backlash recorded |
| 2 | Calibrate tilt: horn angle ↔ plate angle (inclinometer) | Calibration residual ≤ 0.2° over the workspace. Matches the inverse kinematics |
| 3 | Camera measurement | σ ≤ 1 mm on a static ball. Latency measured. Homography validated at tilt |
| 4 | Identify the servo | Step and chirp tests: τ or (ωn, ζ), rate and acceleration limits under load, deadband. Update `parameters.json` and rerun Stage 5 sizing |
| 5 | Measure the friction coefficient | Slip-onset test (§4). Update μ_s and rerun the validity study |
| 6 | Closed-loop balancing (LQR-kf+SR, stationary) | Settles from 50 mm. Terminal error ≤ 2 mm. Compare with S1a |
| 7 | State estimation | Kalman velocity estimate vs filtered camera. Dropout test (S5b) |
| 8 | Mount on the carriage (carriage stationary) | Repeat stage 6. No change beyond measurement noise |
| 9 | Low-acceleration moves (0.5 m/s², then 1 m/s²) | Peak displacement vs the simulated S4 at matched parameters |
| 10 | Full S-curve (2 m/s²) with preview FF | Compare with the simulated 5.3–6.8 mm. Repeat at least 3 times, report the spread |

Keep raw data unedited. Label every result simulated, measured, identified or assumed. A planned but
unperformed stage is future work, not a result.
