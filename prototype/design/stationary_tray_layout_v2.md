# Stationary tray: mechanical layout, iteration v2 (for design review)

**Status:** design review draft, 2026-09-24. Nothing purchased, manufactured or measured. All values
are assumptions or simulation-derived requirements. `sim-v1.0` is unchanged and remains the
reference.

**Decisions applied** (from the review of `stationary_tray_design_study.md`):
- 40 mm servo arm (provisional; 35 mm kept as the documented alternative).
- 5 mm acrylic tray.
- Ø25 mm solid steel ball as the baseline.
- Friction and servo bench tests prepared now (protocols P1 and P2).
- The pivot offset treated as a key design parameter.

**Reproduce:**
```
.venv/bin/python prototype/design/layout_v2_calc.py          # → results/layout_v2/ (about 4 min)
.venv/bin/python prototype/design/pivot_offset_study.py      # → results/pivot_offset/ (about 7 min)
.venv/bin/python -m pytest -q prototype/model                # experimental-model tests (8)
```
Parameters and definitions: `prototype/design/params_stationary_v2.json`.

---

## 1. Layout

![layout](results/layout_v2/layout_40mm.png)

| Item | Value | Note |
|---|---|---|
| Plate | 200 × 200 × 5 mm acrylic, 3 mm rim | Replaceable surface layer optional (§6) |
| Ball-centre limit | ±87.5 mm | Plate half-width minus ball radius |
| U-joint centre | 120 mm above the base plate | Defines both tilt axes: outer ∥ base Y (α), inner ∥ tray x (β) |
| Pivot offset h_p (joint centre → contact surface) | **target ≤ 10 mm**, aim 8 mm | §4 |
| Push-rod joints on the plate | (85, 0) and (0, 85) mm, **at the joint-centre height** | Brackets hang below the plate by h_p − 5 mm, so the analysed kinematics apply unchanged |
| Servo shafts | (45, 0) and (0, 45) mm, 40 mm above the base | Shaft axes ∥ Y (x-servo) and ∥ X (y-servo) |
| Horn | **40 mm** (35 mm alternative) | Horn level when the plate is level |
| Push-rods | 80 mm between ball-joint centres, adjustable ±3 mm | M3 steel; buckling ≈ 500 N ≫ 6 N peak |
| Tilt limits | ±15° commanded (software), **±17° hard stops** on the U-joint yoke, rubber-faced | §2.3 |

## 2. Kinematic checks, 40 mm vs 35 mm

### 2.1 Whole workspace (31 × 31 grid over the square; 21 × 21 at the stops)

| Check | 40 mm, ±15° | 40 mm, ±17° | 35 mm, ±15° | 35 mm, ±17° |
|---|---|---|---|---|
| All configurations reachable | Yes | Yes | Yes | Yes |
| Horn range | −33.2° / +33.5° | −38.1° / +38.7° | −38.6° / +39.3° | −44.6° / +45.9° |
| Transmission angle range | 53.8°–120.6° | 47.7°–124.7° | 47.1°–125.2° | **39.1°**–130.1° |
| Jacobian condition number, max | 1.22 | 1.33 | 1.34 | 1.54 |
| **Velocity ratio** (horn per plate speed), worst / level | **2.55** / 2.13 | 2.74 / 2.13 | 3.18 / 2.43 | 3.62 / 2.43 |
| **Mechanical advantage** (plate moment per horn torque), worst / level | 2.05 / 2.13 | 2.03 / 2.13 | 2.34 / 2.43 | 2.32 / 2.43 |
| Ball-joint articulation, max | 19.1° | 22.2° | 19.1° | 22.2° |
| Rod–rod / rod–post clearance, min | 110 / 78 mm | 107 / 76 mm | 109 / 77 mm | 106 / 74 mm |
| Horn tip above the base, min | 18 mm | 15 mm | 18 mm | 15 mm |
| Forward–inverse kinematics round trip | 4 × 10⁻¹³ rad | | 3 × 10⁻¹³ rad | |

The level-position ratio understates the demand. The worst-case velocity ratio is 20 % (40 mm) to
31 % (35 mm) above the level value, and the minimum mechanical advantage 3.5 % below it.

### 2.2 Single-axis and simultaneous extremes (40 mm; full table incl. 35 mm in `results/layout_v2/extremes.csv`)

| (α, β) | Horn x / y | Transmission x / y | Velocity ratio | Mechanical advantage | Articulation max |
|---|---|---|---|---|---|
| (+15, 0) | −33.2° / 0° | 120.6° / 90° | 2.41 | 2.05 | 15.0° |
| (−15, 0) | +33.5° / 0° | 53.8° / 90° | 2.51 | 2.05 | 15.0° |
| (+15, +15) | −33.2° / −31.7° | 120.6° / 119.4° | 2.47 | 2.21 | 19.1° |
| (+15, −15) | −33.2° / +32.6° | 120.6° / 55.1° | 2.49 | 2.36 | 14.6° |
| (−15, +15) | +33.5° / −31.7° | 53.8° / 119.4° | 2.55 | 2.22 | 19.1° |
| (−15, −15) | +33.5° / +32.6° | 53.8° / 55.1° | 2.55 | 2.40 | 14.3° |
| (−17, −17) (stop corner) | +38.7° / +37.3° | 47.7° / 49.7° | 2.74 | 2.53 | 15.9° |
| (±17, +17) (stop corner) | ∓38.1° / −35.7° | 47.7–124.7° / 122.8° | 2.58–2.74 | 2.22–2.24 | 22.2° |

Articulation is measured with the horn-end stud parallel to the servo shaft and the plate-end stud
parallel to the other tilt axis. **Specify ball links for ≥ 25° articulation.**

### 2.3 Do the stops keep the linkage out of trouble?

The largest tilt square the linkage covers while keeping every transmission angle inside the band
[floor, 180° − floor]:

| Floor | 40 mm | 35 mm |
|---|---|---|
| 30° | 21.5° (stop margin 4.5°) | 18.75° (margin 1.75°) |
| 40° | 19.0° (**margin 2.0°**) | 16.75° (**margin −0.25°**) |

**With the 40 mm horn, the ±17° stops are reached before any configuration with a transmission angle
below 47.7°.** With 35 mm, the stops allow 39.1°, just inside the 40° preference, so the stops
would need to move to about 16.5°. This is a further reason to prefer 40 mm.

- Horn travel needed to reach the stops: ±38.7°. Set the servo's own travel limits beyond this and
  below the linkage limit.
- A stalled servo presses a stop with 23.6 N per N·m of servo torque at a 90 mm stop radius. Firmware
  must detect a stall and back off (see P2, T10).

## 3. Torque and speed requirement

Loads were recomputed for each horn from all 32 valid simulated runs with the second-order servo
(LQR-kf, LQR-kf+SR, LQR-kf+FFp+SR and LQR-diff+SR; 8 scenarios each). The conservative envelope
treats the ball as fixed at the rim and uses worst-case geometry.

| Quantity | 40 mm | 35 mm |
|---|---|---|
| Simulated peak torque with +SR / RMS | 0.079 / 0.012 N·m | 0.069 / 0.010 N·m |
| Simulated peak horn speed with +SR | 5.7 rad/s | 6.6 rad/s |
| Simulated peak torque / speed without shaping (LQR-kf) | 0.238 N·m / 7.1 rad/s | 0.208 N·m / 8.2 rad/s |
| Envelope at 113 rad/s², 3 rad/s (plate) | 0.140 N·m | 0.123 N·m |
| Horn speed at 3 rad/s plate, worst geometry | 7.6 rad/s | 9.5 rad/s |
| Horn acceleration at 113 rad/s² plate, worst geometry | 288 rad/s² | 360 rad/s² |
| Peak push-rod force / U-joint support force | 5.9 N / 5.0 N | same |

**Requirement points** (torque × 2.5), which must hold **at the same time**:

| Point | 40 mm | 35 mm |
|---|---|---|
| A: simulated peak with +SR | 0.20 N·m at 5.7 rad/s | 0.17 N·m at 6.6 rad/s |
| **B: envelope with +SR (screening point)** | **0.35 N·m at 7.6 rad/s** | 0.31 N·m at 9.5 rad/s |
| C: without shaping | 0.59 N·m at 7.1 rad/s | 0.52 N·m at 8.2 rad/s |

![torque-speed](results/layout_v2/torque_speed_v2.png)

Linear screening (for point B, the maximum datasheet no-load time for 60° at a given stall torque):

| Stall torque at the operating voltage | 0.5 | 1.0 | 1.5 | 2.0 N·m |
|---|---|---|---|---|
| 40 mm horn | 0.041 s | 0.089 s | 0.105 s | 0.113 s |
| 35 mm horn | 0.042 s | 0.076 s | 0.087 s | 0.093 s |

For the same servo, the 40 mm horn allows a slower servo, by 0.013–0.020 s per 60° over the
1–2 N·m range.

### Servo selection criteria (no servo chosen)

1. **Torque–speed:**
   - If the manufacturer gives a torque–speed curve at the supply voltage, point B must lie under
     it with ≥ 10 % speed margin.
   - If only stall torque and no-load speed are given, apply the linear screen above. That only
     qualifies a candidate for the bench test, which is decisive (P2, T6).
2. **Response:**
   - Small-step time constant ≤ 40 ms target, ≤ 80 ms acceptable (plate-equivalent).
   - Latency: command to motion ≤ 10 ms; total loop ≤ 40 ms.
3. **Precision:** horn deadband ≤ 0.2–0.25° (plate ≤ 0.1°); repeatability ≤ 0.1–0.2°.
4. **Mechanics:**
   - Output travel ≥ ±45°; metal gears; a bearing-supported, clamped output spline.
   - A mounting pattern that allows the §1 shaft positions.
5. **Electrical:**
   - Known operating voltage; stall current within the supply rating.
   - Command update rate stated (> 50 Hz preferred).
6. **Thermal:** holds 0.026 N·m continuously (ball at the rim) with no drift over 10 min (P2, T9).

## 4. Pivot offset h_p

### 4.1 Model

With the joint centre h_p below the contact surface, the ball centre sits r + h_p above the pivot.
Re-deriving the rolling model shows that:
- the no-slip condition is unchanged, because it involves only the contact point;
- every frame term (Ω̇×ρ, Ω×(Ω×ρ), and the specific force) uses ρ_z = r + h_p;
- the rolling terms keep r.

This is implemented in `prototype/model/exp_model.py`. It does not modify `sim-v1.0`.
- **h_p = 0:** bit-identical to the frozen model.
- **h_p = 12 mm:** matches the independent inertial rigid-body reference (`python/tests`, imported
  read-only) to **1 × 10⁻⁸ m**; the contact force matches to 10⁻⁶ g.
- **Discrimination:** the frozen model misses the same reference by > 0.1 mm, so the test tells them
  apart.

### 4.2 Consequences (frozen engine, controllers and scenarios; both servo models)

| h_p [mm] | 0 | 5 | 10 | 15 | 20 | 30 |
|---|---|---|---|---|---|---|
| Tilt "kick" scale (r + h_p)/r | 1.0 | 1.4 | 1.8 | 2.2 | 2.6 | 3.4 |
| S4 peak, LQR-kf+FFp (1st / 2nd-order servo) [mm] | 5.3 / 5.8 | 5.7 / 6.3 | 6.2 / 7.0 | 6.9 / 7.7 | 7.6 / 8.6 | 9.3 / 10.6 |
| S4 peak, LQR-kf+FFp+SR [mm] | 6.8 / 7.4 | 7.3 / 8.0 | 8.0 / 8.8 | 8.7 / 9.7 | 9.6 / 10.9 | 12.0 / 14.4 |
| μ_req max, LQR-kf, S4, 2nd-order servo | 0.120 | 0.152 | 0.187 | **0.228 (slip)** | slip | slip |
| μ_req max, LQR-kf, S2 circle, 2nd-order servo | 0.044 | 0.081 | 0.119 | 0.158 | 0.198 | **slip** |
| μ_req max, any +SR run | ≤ 0.047 | ≤ 0.057 | ≤ 0.070 | ≤ 0.084 | ≤ 0.098 | ≤ 0.139 |
| Any failure (7 runs × 2 servo models) | no | no | no | yes | yes | yes |
| Worst peak increase vs h_p = 0 | — | +9 % | +20 % | +33 % | +48 % | +96 % |
| Ball world shift at 15° tilt (camera) | 0 | 1.3 | 2.6 | 3.9 | 5.2 | 7.8 mm |

Regulation (S1) and the circle are affected by a few percent. The feedforward-dominated carriage move
and the friction demand of unshaped control are affected most. Open-loop drift barely changes
(80.3 → 81.6 mm at 10 mm).

### 4.3 Mounting-height target

- **h_p ≤ 10 mm (aim 8 mm).** No failures in the tested runs; preview peak +17 % (5.3 → 6.2 mm);
  unshaped friction demand 0.187, which requires μ_s to be measured well above that (P1 target
  ≥ 0.28).
- **10–15 mm:** usable only with command shaping.
- **> 15 mm:** avoid.

A realistic stack is the 5 mm plate, plus 0–1.5 mm of surface layer, plus the joint centre's depth
below the plate underside. That makes 10 mm hard to reach with a joint hung below the plate. Options
for review:
- (a) A thin, stiff hub plate under the acrylic, with the cross-pin axes 3–4 mm below the underside.
- (b) A shallow pocket in the plate underside at the joint (check local stiffness).
- (c) A custom low-profile gimbal cross whose centre sits in a plate cut-out closed by a thin flush cap.

**In every case, measure h_p after assembly and enter it in the experimental model.** The camera
calibration must include the h_p sin(tilt) shift.

## 5. Tray inertia (5 mm acrylic, retained)

| Plate | Mass | Inertia | Inertia torque at 113 rad/s² (plate / horn, 40 mm) |
|---|---|---|---|
| Acrylic 5 mm (build) | 0.302 kg | 1.03 × 10⁻³ kg·m² | 0.116 / 0.055 N·m |
| Acrylic 3 mm (later experiment) | 0.207 kg | 0.71 × 10⁻³ kg·m² | 0.080 / 0.038 N·m |

The 5 mm plate costs about 0.017 N·m of peak horn torque against the 3 mm plate, which is already
inside the requirement points. It is kept for flatness and stiffness.

## 6. Structural plate with a replaceable contact surface

| Surface layer | 0 (bare acrylic) | 0.5 mm | 1.0 mm | 1.5 mm |
|---|---|---|---|---|
| Added mass (density 1200 kg/m³ assumed) | 0 | 24 g | 48 g | 72 g |
| Tray inertia [10⁻³ kg·m²] | 1.03 | 1.11 | 1.19 | 1.27 |
| h_p increase | 0 | +0.5 mm | +1.0 mm | +1.5 mm |

**Recommendation:** design the 5 mm acrylic plate as the structural part, and let the rim frame clamp
an optional surface sheet at its edges. Bare acrylic is then simply "layer = 0".
- **Benefits:** friction candidates can be swapped without new machining; the flatness reference
  stays the structural plate.
- **Costs:**
  - up to +23 % inertia;
  - each layer adds its thickness to h_p;
  - a soft layer can raise rolling resistance (P1, §7);
  - a badly laid sheet can hurt flatness (target ≤ 0.17 mm per 100 mm).

## 7. Bench tests and the decisions they resolve

| Protocol | Measures | Resolves |
|---|---|---|
| **P1: friction by slip onset** (`prototype/experiments/protocols/P1_friction_slip_onset.md`) | μ_s from the incline at which rolling turns into slipping (translation vs rotation tracked), μ_k two ways, γ_eff, rolling resistance; cross-check by a fixed-ball sled | Tray surface (lower bound μ_s ≥ 0.28 target); whether the replaceable surface is needed; whether the ball can be marked; whether +SR is mandatory; surface thickness for h_p; μ_s for `exp-v0.x` |
| **P3: tray flatness and stiffness** (`prototype/experiments/protocols/P3_tray_stiffness_flatness.md`) | Height maps under no load, the ball at the centre and corners (1× and 2×), with and without the surface layer; rigid tilt vs plate bending | Whether to stiffen the plate before tuning; flatness bias and compliance for `exp-v0.x` |
| **P2: servo bench** (`prototype/experiments/protocols/P2_servo_bench.md`) | Response, latency, deadband, backlash, repeatability, loaded torque–speed curve, frequency response, endurance, stall behaviour, with the reflected tray inertia (3.4 × 10⁻⁴ kg·m² at a 40 mm horn) | Servo selection; 40 vs 35 mm horn; shaping limits; actuator model for `exp-v0.1`; supply and update rate |

Neither test needs the assembled tray. Both can run alongside component evaluation.

## 8. Open items for this review

1. Confirm 40 mm as the build horn (the stop margin and speed favour it; P2 can still reverse it
   if all candidates are torque-limited).
2. Choose the pivot approach, (a), (b) or (c) in §4.3, to meet h_p ≤ 10 mm.
3. Confirm stops at ±17° on the yoke with rubber faces, software limit ±15°, and ball links rated for
   ≥ 25° articulation.
4. Confirm the replaceable-surface design (§6).
5. Approve running P1 and P2 before any purchase beyond test samples and 1–2 candidate servos.
