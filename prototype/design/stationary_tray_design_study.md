# Stationary two-axis tray: engineering design study (draft for review)

**Status:** draft, 2026-09-24. Nothing has been bought, built or measured. Every mass, dimension and
friction value below is an **assumption** carried from the frozen simulation baseline `sim-v1.0`
(`39faffc`), and every load is a **requirement** derived from simulation. None of it is a
manufacturer specification or a measurement.

**Reproduce:** `.venv/bin/python prototype/design/stationary_design_calc.py` writes every number here
to `prototype/design/results/design_calc.json`, plus `horn_trade.csv` and three figures. It reads the
baseline (`config/parameters.json`, `python/bbp/mechanism.py`, `python/bbp/hardware.py`,
`results/stage5/`) read-only.

---

## 1. What carries over from the simulation, and how firmly

| Quantity | Baseline value | Class | Why |
|---|---|---|---|
| Tilt range needed | ≥ ±13° usable, ±15° commanded | **Requirement** | Preview FF uses ≤ 12.9° at 2 m/s²; nothing gained beyond ~13° (tilt sweep) |
| Plate-tilt rate actually used | ≤ 3 rad/s with shaping (+SR); ≤ 8 rad/s peak without | **Requirement** | Stage 5 loads from the second-order-servo logs |
| Plate angular acceleration used | ≤ 113 rad/s² with +SR; ≤ 372 without | **Requirement** | same |
| Servo lag | τ = 40 ms (80 ms still valid in G7; 120 ms fails LQI) | **Requirement band** | G7 grid; the exact form is unknown |
| Camera | 50 Hz, σ ≤ 1 mm; latency ≤ 1 sample (≤ 2 still valid) | **Requirement** | G5, G7 latency and noise cases |
| Friction | μ_s = 0.2 | **Provisional assumption** | Valid runs need up to 0.185: must be measured |
| Tray 200 × 200 mm acrylic 5 mm, 0.30 kg | as listed | **Design choice** (changeable) | Sizes the inertia load |
| Ball: solid steel Ø25 mm, 64.2 g, γ = 5/7 | as listed | **Design choice** (changeable, but changes γ and loads) | Model parameter |
| Linkage: attach radius 85 mm, horn 35 mm, rod 80 mm | as listed | **Design choice** | Stage 5 kinematics |
| Servo rate limit 8 rad/s (plate) | as listed | **Simulation assumption, not a requirement** | Controllers never use more than ~3 rad/s with +SR |
| Pivot in the plate's top surface (A3) | offset 0 | **Model assumption that hardware cannot meet exactly** | See §2.4 |

Two findings from this review change how the baseline values should be read:
1. **The simulated servo is faster than the controllers need.** The 8 rad/s rate limit is a modelling
   assumption. The requirement is the rate actually used: 3 rad/s at the plate with shaping.
2. **Rates and torques convert non-uniformly to the horn.** At level, horn rate = 2.43 × plate rate,
   but near the ±15° corners it is up to 3.14× (§3.3). Sizing must use the worst case.

## 2. Mechanical concept and dimensional layout

Kept from the baseline: a **passive central universal joint** carries the tray and defines the two
tilt axes, and **two servo-driven push-rods** attach under the +x and +y plate edges.

![layout](results/layout.png)

### 2.1 Preliminary dimensions (assumed; `layout_mm` in the JSON)

| Item | Value |
|---|---|
| Plate | 200 × 200 mm, 5 mm acrylic, 12 mm rim (3 mm wall) |
| Ball-centre limit | ±87.5 mm (half-width − ball radius) |
| U-joint centre | 120 mm above the base (150 mm in model coordinates, base at 30 mm) |
| Push-rod joints on the plate | (85, 0) and (0, 85) mm from the centre, in the plate plane |
| Servo shafts | (50, 0, 70) and (0, 50, 70) mm: 40 mm above the base, horn level at the level plate |
| Horn / rod length | 35 mm / 80 mm between joint centres |
| Tray mass, inertia about each tilt axis, CoM | 0.302 kg, 1.03 × 10⁻³ kg·m², 1.3 mm below the pivot |
| Ball at the rim, as inertia | 64.2 g × 87.5² mm² = 0.49 × 10⁻³ kg·m² (48 % of the tray) |

The U-joint gimbal order must match the model: outer axis ∥ base Y (α), inner axis ∥ tray x (β),
i.e. R = R_Y(α) R_x(−β). If the joint is built the other way round, the experimental model must
use the actual order.

### 2.2 Degrees of freedom

Bodies: base, tray, 2 horns, 2 rods (n = 6). Joints: U-joint (f = 2), two servo revolutes (f = 1),
four ball joints (f = 3). Kutzbach–Grübler:

M = 6(n − 1) − Σ(6 − fᵢ) = 30 − [4 + 2 × (5 + 3 + 3)] = **4**

That is 2 actuated DOF (the tilts) plus 2 idle DOF: each rod can spin about its own axis, which does
not move the tray. The mechanism is therefore exactly actuated. The linkage Jacobian has full rank
everywhere in ±15° (condition number ≤ 1.34), so there is no singularity in the workspace.

### 2.3 Kinematics

- **Inverse** (plate tilts → horn angles): closed form per servo. The rod constraint
  |P(α, β) − H(θ)| = l_r reduces to d₁ cos θ + d₃ sin θ = K, solved as θ = atan2(d₃, d₁) ± acos(K/ρ),
  taking the branch nearest the level horn. This is the baseline's tested `mechanism.linkage`.
- **Forward** (horn angles → plate tilts): no closed form. Newton iteration on the inverse
  kinematics, using the linkage Jacobian. Implemented in the design script; the round trip over the
  ±15° grid returns the plate angles to **3.9 × 10⁻¹³ rad**. The controller needs the forward map
  only for calibration and logging (it commands tilts through the inverse map).

### 2.4 Pivot offset from the contact plane: a design constraint

The model (assumption A3) puts the U-joint centre in the plate's top surface. A real joint sits below
the plate by roughly the plate thickness plus half the joint yoke. That offset h_p adds to the ball's
height above the pivot in the rotation terms (ρ_z = r + h_p instead of r = 12.5 mm), so h_p = 10 mm
would nearly double the "tilt kick" that separates the full model from the reduced one.

- **Design rule:** keep h_p as small as practical (thin plate over a low-profile joint yoke).
- **Measure h_p** after assembly.
- The frozen code cannot represent h_p. Adding it belongs in the experimental model (§6), not
  `sim-v1.0`.

## 3. Kinematic feasibility (from `design_calc.json`)

### 3.1 Reachability

| Check | ±15° (command limit) | ±17° (mechanical stop) | Criterion |
|---|---|---|---|
| Every configuration reachable | Yes | Yes | — |
| Horn angle range | −38.6° to +39.3° | −44.6° to +45.9° | Within the servo's travel |
| Transmission angle (horn–rod) | 47.1°–125.2° | 39.1°–130.1° | Stay away from 0°/180° (toggle); ≥ 40° preferred |
| Jacobian condition number | ≤ 1.34 | ≤ 1.54 | Near 1 = uniform |
| Rod–rod / rod–post clearance | ≥ 109 / ≥ 77 mm | ≥ 106 / ≥ 74 mm | > 0 |
| Horn tip above base | ≥ 18 mm | ≥ 15 mm | > 0 |

With a transmission-angle floor of 30°, the linkage reaches **18.5°** in both axes, so the 17°
mechanical stops, not the linkage, define the travel limit. Servo and yoke *bodies* are not modelled:
check them in CAD.

### 3.2 Horn-length trade (rod 80 mm, attach radius 85 mm)

![horn trade](results/horn_trade.png)

| Horn [mm] | Horn range for ±15° | Min transmission | cond(J) | Horn rate / plate rate (worst) | Torque envelope at 113 rad/s² [N·m] |
|---|---|---|---|---|---|
| 25 | −59° to +66° | 14.8° | 3.71 | 12.2 | 0.088 |
| 30 | −46° to +48° | 36.9° | 1.62 | 4.43 | 0.105 |
| **35 (baseline)** | −39° to +39° | 47.1° | 1.34 | 3.14 | 0.123 |
| 40 | −33° to +34° | 53.8° | 1.22 | 2.51 | 0.141 |
| 45 | −29° to +29° | 58.6° | 1.16 | 2.12 | 0.158 |
| 55 | −24° to +24° | 65.2° | 1.12 | 1.64 | 0.195 |

A longer horn trades speed for torque. Servo power (torque × speed) at the plate is set by the load,
not the ratio. Short horns (≤ 30 mm) also approach toggle at the corners. **35–40 mm is a sound
range; the choice should follow the servo's measured torque–speed curve.** A 25 mm horn is ruled out.

### 3.3 Speed and acceleration at the horn

The rate ratio is dθ/dα = 2.43 at level but up to **3.14** in the corners (3.19 when both axes move).

| Case | Plate | Horn (worst geometry) |
|---|---|---|
| Shaping rate limit | 3 rad/s | 9.4 rad/s |
| Simulated peak with +SR (LQR-diff+SR) | — | 6.6 rad/s |
| Simulated peak without shaping (LQR-kf) | — | 8.2 rad/s |
| Simulation's servo rate assumption | 8 rad/s | 25.1 rad/s (not a requirement) |
| Angular acceleration, +SR peak | 113 rad/s² | 355 rad/s² |
| Angular acceleration, unshaped peak | 372 rad/s² | 1170 rad/s² |

The J̇ term in the acceleration conversion is neglected; it adds a few percent at 3 rad/s.

## 4. Loads

### 4.1 Static torque: effect of the ball's position

Servo torque = Jᵀ × plate moment (virtual work, baseline `hardware.servo_torques`, tested for power
balance to 1e-6).

| Case | τ_x [N·m] | τ_y [N·m] |
|---|---|---|
| Ball at the centre, level | 0 | 0 |
| Ball at the rim (+x), level | 0.0227 | 0 |
| Ball at the rim (+x), 15° both axes | 0.0179 | −0.0004 |
| Ball at a corner, 15° both axes | 0.0183 | 0.0186 |
| No ball, 15° both axes (tray CoM offset) | −0.0004 | −0.0004 |

Static loads are small. The worst is the ball at the rim on a level plate: m g x × l_h/a = 0.023 N·m.

### 4.2 Dynamic torque envelope

Worst over tilt corners (0, ±15°), ball positions (centre, edges, corners at the rim limit), and
signed rates and accelerations on both axes. The ball is treated as a point mass fixed at its centre,
which is **conservative**: a rolling ball partly lets go tangentially.

| Acceleration, rate (plate) | Envelope [N·m] | Simulated peak, valid runs [N·m] (Stage 5) |
|---|---|---|
| 50 rad/s², 3 rad/s (shaper command limit) | 0.069 | — |
| 113 rad/s², 3 rad/s (simulated peak with +SR) | **0.123** | 0.069 (LQR-kf+SR, LQR-diff+SR) |
| 372 rad/s², 8 rad/s (simulated peak without shaping) | 0.363 | 0.208 (LQR-kf) |

**Effect of the ball moving away from the centre** (113 rad/s², 3 rad/s):

| Ball position | Envelope [N·m] |
|---|---|
| Centre (same as no ball) | 0.053 |
| At the rim, on an axis | 0.099 |
| At a rim corner | 0.122 |

The ball at the rim more than doubles the dynamic torque. Its inertia at the rim is half the tray's.

**RMS (continuous) torque** in the simulated valid runs with +SR: ≤ 0.010 N·m. The servo mostly
holds small loads; thermal duty is low.

### 4.3 Servo requirement: torque *and* speed together

A datasheet **stall torque is the torque at zero speed**. It cannot be used as an operating
capability. For a DC-motor servo, speed falls roughly linearly with load:
ω(τ) ≈ ω₀ (1 − τ/τ_stall). A servo meets a requirement point (τ_req, ω_req) only if

ω₀ (1 − τ_req/τ_stall) ≥ ω_req, i.e. t₆₀ ≤ (π/3)(1 − τ_req/τ_stall)/ω_req,

where t₆₀ is the datasheet no-load time for 60°. Requirement points, with the baseline's torque
safety factor of 2.5:

| Point | τ_req [N·m] | ω_req [rad/s] | Max t₆₀ if τ_stall = 0.5 / 1.0 / 1.5 / 2.0 N·m |
|---|---|---|---|
| A: with +SR (simulated peak × 2.5) | 0.17 | 6.6 | 0.104 / 0.132 / 0.141 / 0.145 s |
| B: with +SR, envelope (×2.5, worst geometry) | 0.31 | 9.4 | 0.043 / 0.077 / 0.088 / 0.094 s |
| C: without shaping (LQR-kf peak × 2.5) | 0.52 | 8.2 | n/a / 0.062 / 0.084 / 0.095 s |

![torque-speed](results/torque_speed.png)

- **Screen candidates against point B**, and use command shaping on hardware.
- Point C is harder; running without shaping would need a noticeably faster, stronger servo.
- The linear torque–speed line is an approximation: hobby-servo electronics limit current and change
  with supply voltage. **Every candidate must be bench-measured** (§7, step 5), and the datasheet voltage
  must match the supply you will use.
- **Also required, and not visible on a datasheet:** a small-step plate-angle time constant ≤ 40 ms
  (≤ 80 ms acceptable per G7), total command latency within the budget in §4.6, and a deadband small
  enough for §4.5.

### 4.4 Push-rods, U-joint, end stops

- **Push-rods:** simulated peak axial force 2.0 N with +SR and 5.9 N without. An M3 steel rod
  (2.4 mm root diameter, pinned–pinned, 80 mm) buckles at ≈ 500 N, so strength is not the issue.
  Play in the ball links is, because it becomes tilt backlash.
- **U-joint:** static load 3.6 N (tray + ball), simulated peak 5.2 N. It needs ≥ ±20° per axis (clear
  of the 17° stops), intersecting axes and minimal play. Its centre height sets h_p (§2.4).
- **End stops:** the linkage reaches 18.5°, so place hard stops at **±17°** on the tray or yoke.
  Commands are limited to ±15° in software.
  - Impact energy if the tray hits a stop at 8 rad/s: ½ I ω² = 0.049 J (0.007 J at 3 rad/s), with the
    ball at the rim. Rubber bumpers are enough.
  - A servo driving into a stop presses with 27 N per N·m of servo torque (at a 90 mm stop radius).
    A stalled servo overheats, so firmware must detect "commanded beyond limit / not moving" and
    back off.

### 4.5 Deadband and flatness

A plate-angle error δ that the servo does not correct leaves an unopposed ball acceleration γ g δ:

| Plate deadband | 0.05° | 0.1° | 0.25° | 0.5° |
|---|---|---|---|---|
| Ball acceleration [mm/s²] | 6.1 | 12.2 | 30.6 | 61.1 |

Horn deadband maps to plate deadband ×0.41 at level. **Target plate deadband and backlash ≤ 0.1°**,
i.e. horn deadband ≤ ~0.25°. That needs to be measured, not assumed.

Plate flatness has the same effect: a 0.1° local slope is 0.17 mm over 100 mm.

### 4.6 Sensing and latency budget (stationary phase)

| Quantity | Requirement | Basis |
|---|---|---|
| Frame rate | ≥ 50 fps (if the camera runs at another rate, re-run the design at that T_s) | Controller period |
| Resolution | ≥ 75 px across a 0.25 m field of view (≤ 3.3 mm per pixel, for 1 mm σ at 0.3 px centroid noise) | Stage 5 method |
| Exposure | ≤ 1–2 ms (blur 0.35–0.7 mm at 0.35 m/s) | Stage 5 |
| Shutter | Global shutter preferred: a rolling shutter skews a moving ball | — |
| End-to-end latency | ≤ 20 ms target, ≤ 40 ms maximum (exposure → command at the servo) | G7 latency cases |
| Tilt correction | At 15° the tray foreshortens by up to 3.0 mm at the rim, and the ball centre (12.5 mm above the surface) shifts 3.2 mm in the image. Correct with the tilt angle and a calibrated homography | Geometry |

**Latency budget:** capture and transfer + image processing + controller + command transport + servo
command update. A 50 Hz servo pulse frame alone can add up to 20 ms, so check whether the servo
accepts a faster update rate. **Measure the total** (§5).

## 5. Parameters that must be measured

Order = priority. Each measurement updates a *versioned experimental model* (§6), never `sim-v1.0`.

| # | Quantity | Baseline assumption | Method | Updates |
|---|---|---|---|---|
| 1 | **Static friction μ_s**, ball on each candidate surface | 0.2 | Incline slip onset. A rolling ball needs μ ≥ (2/7) tan θ, so μ_s = (2/7) tan θ_slip. Slip angles: μ = 0.10 → 19.3°, 0.15 → 27.7°, 0.20 → 35.0°, 0.30 → 46.4°. Detect slip as the ball's acceleration departing from (5/7) g sin θ (camera or timing gates). ≥ 5 repeats per surface; use the lower bound | `contact.mu_s`; rerun the contact study and validity labels. **Choose a surface with μ_s comfortably above 0.185** |
| 2 | Rolling resistance and effective γ | none; γ = 5/7 | Break-away angle (smallest tilt that starts the ball) and coast-down; slope of acceleration vs sin θ gives γ_eff | New model term (exp model code); γ |
| 3 | **Servo dynamics** under load | τ = 40 ms, 8 rad/s | Small (1–2°) and large (10°) steps, chirp, with the tray mounted; plate angle from an IMU gyro at ≥ 500 Hz (the 50 Hz camera is too slow). Fit first- or second-order, rate and acceleration limits | `actuator.*`; re-design LQRs-kf; rerun G7-type grid and contact study |
| 4 | Deadband and backlash | none | Slow triangle command sweep; plate-angle hysteresis | New nonlinearity (exp model code); compare with §4.5 |
| 5 | End-to-end latency | 0 samples | Controller toggles an LED in view; count frames to detection. Add the servo command path | `sensor.latency_samples` |
| 6 | Camera noise and bias | σ = 1 mm | Static ball at grid positions over the tray, at level and at tilt | `sensor.position_noise_std`; bias map |
| 7 | Horn → plate calibration | nominal linkage | Grid of horn commands; plate angles by inclinometer or IMU; least-squares fit of linkage dimensions and zero offsets through the IK model. Residual ≤ 0.2° | `mechanism.*` |
| 8 | Pivot offset h_p | 0 | Height gauge or calipers | New model term (exp model code) |
| 9 | Tray mass, CoM, inertia | 0.302 kg, 1.03 × 10⁻³ kg·m² | Scale; balance; bifilar/trifilar pendulum period | `hardware.plate`; re-check §4 |
| 10 | Ball mass and diameter | 64.2 g, 25 mm | Scale, calipers | `ball.*` |
| 11 | Plate flatness and level offset | flat, 0° | Straightedge or dial gauge; find the horn commands where the ball does not roll | Zero offsets; bias |

**Why friction comes first:** it can be measured with a surface sample and a hinged board before the
tray exists, and it decides the tray surface (a component choice). Valid simulated runs already need
0.185 against the assumed 0.2. Softer, grippier surfaces raise μ_s but also raise rolling resistance
(#2), which acts like a deadband, so measure both on each candidate.

## 6. Documentation and model versioning

- `sim-v1.0` stays frozen. Nothing in `config/`, `python/bbp/`, `matlab/` or `report/` changes.
- **Experimental model** (`prototype/model/`): `exp-v0.0` = `sim-v1.0` parameters with no
  overrides. Each measurement adds a versioned override file with value, uncertainty, method, date and
  the raw-data file, loaded through the baseline's `load_params(overrides=...)`.
- Model-structure changes the frozen code cannot express (pivot offset, rolling resistance, backlash)
  go into a separate experimental package that wraps `bbp`. Add them only when measurements show they
  matter.
- Raw data is stored unedited under `prototype/experiments/`. Every result is labelled measured,
  identified, simulated or assumed.

## 7. Components (specifications are requirements, not part choices)

| Item | Qty | Required specification |
|---|---|---|
| Tilt servo (or geared motor + encoder) | 2 (+1 spare) | Meets point B in §4.3 at the actual supply voltage; small-step time constant ≤ 40 ms (≤ 80 ms acceptable); horn deadband ≤ ~0.25°; travel ≥ ±50°; metal gears and a clamped spline output; command update rate stated (prefer > 50 Hz) |
| Servo horns | 2 | Metal, clamping, 35–40 mm joint centre (§3.2) |
| Push-rods with ball links | 2 | 80 mm between joint centres, adjustable (turnbuckle) ±3 mm, low-play ball links, M3 |
| Universal joint | 1 | ≥ ±20° per axis, intersecting axes, minimal play, ≥ 10 N load with margin, low profile (small h_p) |
| Tray | 1 (+ spare surfaces) | 200 × 200 mm, 5 mm acrylic (or 3 mm acrylic / 2 mm aluminium; §9), 12 mm rim, flatness ≤ 0.17 mm per 100 mm; top surface chosen by the friction test |
| Balls | several | Ø25 mm solid steel as the baseline; matte finish or coloured for vision; alternatives tested for friction |
| Base, centre post, servo brackets | set | Stiff; servo shafts at the §2.1 positions; hard stops at ±17° with rubber bumpers |
| Camera | 1 | ≥ 50 fps, global shutter preferred, exposure control ≤ 1–2 ms, ≥ 75 px across 0.25 m, low-latency capture; rigid overhead mount |
| Lighting | 1 | Diffuse, flicker-free at the frame rate |
| Controller computer | existing laptop | Runs the Python controllers from the baseline |
| Servo interface | 1 | Microcontroller or servo driver with timed pulse output; logs command times |
| Servo power supply | 1 | Separate from logic; current capacity for both servos stalling; common ground; bulk capacitor |
| Emergency stop | 1 | Hard-wired cut of servo power; fuse |
| Calibration sensors | 1–2 | Digital inclinometer and/or IMU (gyro ≥ 500 Hz) fixed to the tray |

## 8. Preliminary budget (order of magnitude only)

These are rough ranges from general market knowledge, **not quotes**. They exclude the laptop,
tools, 3D-printer access and the later carriage. Replace them with real quotes before buying.

| Category | Range (USD) |
|---|---|
| Servos (2 + 1 spare) | 60–240 |
| Servo interface board | 10–40 |
| Servo power supply | 20–50 |
| Camera | 30–150 (global shutter at the upper end) |
| Universal joint | 10–40 |
| Push-rods and ball links | 10–20 |
| Tray (cut acrylic) and surface samples | 20–50 |
| Base, post, brackets, printing, fasteners | 20–60 |
| Balls | 10–30 |
| E-stop, fuse, wiring | 15–30 |
| Inclinometer / IMU | 20–40 |
| Lighting | 15–30 |
| **Total** | **≈ 250–800** |

## 9. Major risks and mitigations

| # | Risk | Effect | Mitigation |
|---|---|---|---|
| 1 | Servo slower or laggier than τ = 40–80 ms, or large command latency | Lost phase margin; the servo was the dominant uncertainty in simulation | Bench-test candidate servos on a dummy inertia **before** CAD is final. Keep +SR. Re-design LQRs-kf on the identified servo. Choose horn length from the measured curve |
| 2 | μ_s not comfortably above 0.185 | Slip during fast corrections | Friction test first; choose the surface; keep shaping |
| 3 | Rolling resistance (soft surfaces) | Deadband-like steady-state error | Measure with friction; trade off; LQI only if needed |
| 4 | Pivot below the contact plane (h_p) | Model mismatch in fast tilts | Low-profile joint; measure h_p; extend the experimental model |
| 5 | Backlash and deadband (gears, ball links) | Limit cycles | Quality ball links, clamped horns; measure; keep plate deadband ≤ 0.1° |
| 6 | Camera latency, rolling shutter, reflections from the steel ball | Delay, noise, bias | Low-latency capture, short exposure, diffuse light, matte or coloured ball; measure latency |
| 7 | Supply sag when both servos accelerate | Resets, erratic motion | Separate supply with margin and bulk capacitance; log supply voltage |
| 8 | Linkage near the corners (transmission 39° at 17°) | High rod forces at the stops | Stops at 17°, software ±15°; horn 35–40 mm |
| 9 | Plate flex or poor flatness | Position-dependent bias | 5 mm acrylic or aluminium; measure; bias map |
| 10 | U-joint axis order or orthogonality differs from the model | Axis coupling | Include in the calibration fit (§5 #7) |
| 11 | Safety: stalled servo at a stop, pinch points, ball ejection | Damage, injury | E-stop, stall detection and back-off, low initial gains, ball-loss detection, guards |

Plate options (same size, rim and yoke; densities assumed):

| Plate | Mass [kg] | Inertia [10⁻³ kg·m²] | Inertia torque at 113 rad/s² (plate) [N·m] |
|---|---|---|---|
| Acrylic 5 mm (baseline) | 0.302 | 1.03 | 0.116 |
| Acrylic 3 mm | 0.207 | 0.71 | 0.080 |
| Aluminium 2 mm | 0.324 | 1.24 | 0.140 |
| Aluminium 3 mm | 0.432 | 1.60 | 0.181 |

## 10. Staged build and validation plan

Each stage ends with an acceptance test. Do not start the next stage until it passes. The carriage
comes only after reliable stationary balancing.

| # | Stage | Deliverable | Acceptance |
|---|---|---|---|
| 1 | Stationary tray mechanical design | This study, reviewed; open questions settled (horn length, plate material, h_p approach) | Review sign-off |
| 2 | Actuator and linkage feasibility | Bench test of 1–2 candidate servos on a dummy inertia equal to tray + ball at the rim (1.5 × 10⁻³ kg·m² at the plate) | Measured torque–speed and step response meet point B and τ ≤ 80 ms |
| 3 | Component selection | Parts list with datasheets and quotes (the friction test decides the surface) | Every item meets §7; budget agreed |
| 4 | CAD and assembly | CAD with servo and yoke bodies; assembled tray | ±17° reached on the stops; no binding; clearances and h_p measured; backlash recorded |
| 5 | Actuator identification | Step, chirp, deadband and latency data, raw and fitted | Model fit residuals reported; `exp-v0.1` actuator parameters |
| 6 | Friction measurement | Incline tests for the chosen surface and ball, plus rolling resistance | μ_s with spread; `exp-v0.x` contact parameters; validity study rerun |
| 7 | Camera calibration | Homography with tilt correction; noise and bias maps; latency | σ ≤ 1 mm static; latency ≤ 40 ms |
| 8 | Stationary balancing | LQR-kf+SR first, gains from the experimental model | Settles from 50 mm; terminal error ≤ 2 mm; no stop contacts |
| 9 | Comparison with `sim-v1.0` and the experimental model | Measured vs simulated S1 and S2 responses, with repeat spread | Mismatch quantified and explained |
| 10 | Carriage integration, then moving-base experiments | Only after 8–9 pass | Separate plan |

**Recommended adjustment for review:** run the friction test (stage 6) and a single-servo bench test
(stage 2) **early and in parallel with stage 3**. Both are cheap, need no assembled tray, and decide
the surface and the servo, which are the two largest risks.

## 11. Open questions for review

1. Horn length: keep 35 mm, or move to 40 mm for better transmission and lower horn speed
   (+14 % torque envelope)?
2. Plate: keep 5 mm acrylic, or 3 mm acrylic (−31 % inertia) if the flatness check passes?
3. Ball: keep the Ø25 mm steel ball (baseline), or allow a change if friction or vision tests favour
   another ball (which changes γ and the loads, and needs an experimental-model version)?
4. Camera: fixed overhead for the stationary phase, then carriage-mounted later?
5. Approve early friction and servo bench tests before full CAD?
