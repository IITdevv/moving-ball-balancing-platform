# Protocol P1: ball–surface static friction by slip onset (draft for review)

**Status:** procedure only. Nothing has been measured. Equipment is listed as requirements, not
products.

## 1. What this measures, and what it does not

**Measured:** the static friction capacity μ_s of the actual Ø25 mm steel ball on each candidate
tray surface, found as the incline at which a ball released from rest **stops rolling purely and
starts to slip**. Slip is detected directly by comparing the ball's translation with its rotation.
Kinetic friction μ_k and the effective rolling factor γ_eff come from the same runs.

**Not measured by this protocol:**
- The angle at which a resting ball *starts to move*. That angle is set by rolling resistance, surface
  waviness and the ball's seat. It says nothing about static friction, because a ball starts rolling on
  any incline without slipping. Rolling resistance is measured separately (§7).
- Friction under the fast-changing normal load of real balancing. §8 covers the later on-tray check.

## 2. Physics

For a solid sphere (I = (2/5) m r², γ = 5/7) released from rest on an incline θ:

**Pure rolling** (requires |F| ≤ μ_s N):
- a = γ g sin θ, and the angular acceleration is α_b = a / r.
- The friction needed is F/N = (1 − γ) tan θ = (2/7) tan θ.
- The slip velocity v_s = v − ω r stays **zero**.

**Rolling becomes impossible** when (2/7) tan θ > μ_s. The ball then slides and spins at the same time:
- a = g (sin θ − μ_k cos θ)
- α_b = (5/2) μ_k g cos θ / r
- dv_s/dt = g (sin θ − (7/2) μ_k cos θ) > 0, so v_s **grows linearly** from zero.

So the **slip-onset angle θ\*** gives **μ_s = (2/7) tan θ\***.

| μ_s | 0.10 | 0.15 | 0.20 | 0.28 | 0.30 | 0.50 |
|---|---|---|---|---|---|---|
| θ\* | 19.3° | 27.7° | 35.0° | 44.4° | 46.4° | 60.3° |

In a slipping run, μ_k is estimated **twice**, from the translation and from the rotation:
- μ_k = tan θ − a / (g cos θ)
- μ_k = 2 r α_b / (5 g cos θ)

The two must agree; disagreement flags a tracking or marking error. In rolling runs,
γ_eff = a / (g sin θ) checks the 5/7 assumption.

## 3. Acceptance target for the tray surface

Valid simulated runs need μ_req up to **0.185** (`sim-v1.0`). A surface is acceptable if the
**lower bound** of its measured μ_s is **≥ 0.28 (1.5 × 0.185)**, i.e. no slip below θ\* ≈ 44°. A
surface with a lower bound between 0.2 and 0.28 is usable only with command shaping (+SR) and a rerun
of the validity study with the measured value.

## 4. Equipment (requirements)

| Item | Requirement |
|---|---|
| Incline board | Rigid, ≥ 0.4 m long, hinged; adjustable 15°–65°, lockable; the surface sample clamped flat on it (no bubbles; same backing as the tray) |
| Angle measurement | Digital inclinometer, resolution ≤ 0.1°, checked against a reference level |
| Release gate | Hinged fence or a lifting pin that releases the ball **from rest with no spin**, at a marked start line |
| Balls | The Ø25 mm solid steel balls intended for the tray, cleaned the same way before every session |
| Rotation markers | Small matte dots or a thin meridian line in a contrasting colour. Markings touch the surface, so compare marked and unmarked balls in rolling runs (γ_eff) to check they do not change friction |
| Camera | Side view, ≥ 120 fps (240 fps preferred), fixed exposure ≤ 1 ms, frame timing verified against a clock in view; scale bar in the plane of the ball centre |
| Lighting | Diffuse, flicker-free at the frame rate |
| Surface samples | Bare acrylic (as cut), matte/abraded acrylic, and 1–3 thin replaceable layers (e.g. a rubber sheet, cork, anti-slip film). Record thickness: it adds to the pivot offset h_p |
| Environment | Record temperature and humidity; clean surfaces with the same agent and wait time |

## 5. Procedure

1. Clamp surface sample S. Clean ball and surface. Log sample ID, ball ID, temperature, humidity.
2. Set θ to 20°. Measure θ with the inclinometer on the sample surface, next to the track.
3. Place the ball at the start line against the gate. Start recording. Release. Record ≥ 0.25 m of travel.
4. Repeat 5 times at this angle.
5. Increase θ by 2° and repeat. Once slip appears, go back and refine with 0.5° steps between the last
   pure-rolling angle and the first slipping angle.
6. Continue 2 steps beyond onset to obtain μ_k from clearly slipping runs.
7. Repeat the whole sequence on a second day, and with a second ball.

## 6. Analysis

1. Track the ball centre x(t) and the marker angle φ(t) in every frame. Fit a quadratic to x(t) and to
   φ(t) (constant acceleration in both regimes).
2. Slip velocity v_s(t) = ẋ − r φ̇. A run is **slipping** if the fitted dv_s/dt is positive and its 95 %
   interval excludes zero. Otherwise it is **rolling**.
3. θ\* is the midpoint between the last angle where all 5 runs roll and the first where all 5 slip.
   Mixed angles are reported as the transition band.
4. μ_s = (2/7) tan θ\*, reported with the lower bound (2/7) tan θ_last-rolling.
5. From slipping runs: μ_k two ways (§2), with their agreement. From rolling runs: γ_eff.

## 7. Rolling resistance (separate, not μ_s)

On a 0.5°–3° incline, a = γ g (sin θ − c_rr cos θ). The intercept of a against sin θ gives the rolling
resistance coefficient c_rr (equivalently the break-away angle, θ₀ = atan c_rr). Soft surfaces raise
μ_s but also raise c_rr, which acts like a deadband: a plate error below θ₀ does not move the ball.
Choose a surface that satisfies §3 with the smallest c_rr.

## 8. Uncertainty budget (per surface)

| Source | Effect on μ_s |
|---|---|
| Angle reading ±0.1° | (2/7) sec² θ × 0.1° = ±0.0007 at 35°, ±0.0010 at 44° |
| Angle step (0.5° bracket) | ±0.0019 at 35°, ±0.0025 at 44° (half-bracket) |
| Slip detection | With v_s resolution ≈ 5 mm/s over a ≈ 0.4 s run, the detectable excess (7/2) μ cos θ ≈ 0.0005 in μ. Negligible |
| Run-to-run and day-to-day variation | Dominant; estimated from the repeats. Report mean, standard deviation and the lower bound |
| Marker effect | Checked by γ_eff with and without markings |

**Limitations:**
- The normal load is constant during a run (m g cos θ, 0.3–0.6 N over 20°–60°). On the tray it varies with plate motion
  (simulated N/m 2–10 m/s², i.e. 0.13–0.64 N), and friction may depend on load.
- The contact is slow and steady. Real slip in balancing is caused by fast tilt accelerations, not steep
  static tilts.
- Surface wear and contamination change μ over time. Repeat after long test sessions.

## 9. Cross-check and later on-tray check

- **Direct sliding check:** three identical steel balls fixed so they cannot rotate, under a light
  sled loaded so each carries about one ball weight. Tilt until the sled slides: μ_s = tan θ_slide.
  This measures the same steel–surface pair with no rolling kinematics. Agreement within the
  run-to-run spread supports the result.
- **On the assembled tray (after stage 8):** with the ball at a known position, apply tilt-acceleration
  steps of increasing size. Detect slip from the top camera plus marker rotation, and compare with the
  friction demand that the experimental model predicts at onset.

## 10. Decisions this test resolves

1. Which tray surface to build with, and whether the replaceable-surface design is needed.
2. Whether the ball can be marked for rotation tracking without changing friction.
3. μ_s (and c_rr, γ_eff) for experimental model `exp-v0.x`, followed by a rerun of the contact study
   and validity labels.
4. Whether command shaping is mandatory on hardware (if the lower bound is below 0.28).
5. The surface thickness, which adds to the pivot offset h_p.

## 11. Data

Raw videos and the log sheet go to `prototype/experiments/YYYY-MM-DD_P1_friction/raw/`, unedited. The
analysis script and results go to the same folder. Every value is labelled *measured*.
