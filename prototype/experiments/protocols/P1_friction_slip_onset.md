# Protocol P1: static friction of the actual ball–surface pair by slip onset

**Status:** final procedure for review, 2026-09-24. **Not yet performed; nothing has been measured.**
Equipment is listed as requirements, not products.

**Acceptance target (provisional, not a measured value):** the lower bound of μ_s must be at least
**0.28**. That is 1.5 × the largest friction demand in valid simulated runs (0.185, `sim-v1.0`).
Until P1 is done, the simulations keep using the *assumed* μ_s = 0.2, and command shaping stays
mandatory for option B.

## 1. What is measured, and what is not

**Measured**, for the actual Ø25 mm solid steel ball on each candidate contact surface, mounted on a
5 mm acrylic backing as it will be on the tray:

| Quantity | How |
|---|---|
| **μ_s**, static friction capacity | The incline θ\* at which a ball released from rest stops *rolling without slip* and starts to *slip*. Slip is detected from the ball's translation versus its rotation |
| μ_k, kinetic friction | From slipping runs, two independent ways (translation and rotation) |
| γ_eff, effective rolling factor | From rolling runs, a / (g sin θ) |
| c_rr, rolling resistance | Separate low-angle test (§8) |

**Not measured:**
- The angle at which a resting ball *starts to move*. On any incline a free ball starts by rolling
  without slip, so that angle reflects rolling resistance and surface waviness, not static friction.
- Friction under the fast-varying normal load of real balancing. That is checked later on the
  assembled tray (§10).

## 2. Physics: rolling versus slipping

Solid sphere, I = (2/5) m r², γ = 5/7, released from rest on an incline θ, rolling direction x.

| Regime | Translation | Rotation | Slip velocity v_s = ẋ − r φ̇ | Friction used |
|---|---|---|---|---|
| **Rolling** (possible if (2/7) tan θ ≤ μ_s) | a = γ g sin θ | φ̈ = a / r | **stays 0** | F/N = (2/7) tan θ |
| **Slipping** (if (2/7) tan θ > μ_s) | a = g (sin θ − μ_k cos θ) | φ̈ = (5/2) μ_k g cos θ / r | **grows linearly**: dv_s/dt = g (sin θ − (7/2) μ_k cos θ) > 0 | F/N = μ_k |

**Slip onset:** μ_s = (2/7) tan θ\*.

| μ_s | 0.10 | 0.15 | 0.20 | **0.28 (target)** | 0.30 | 0.50 |
|---|---|---|---|---|---|---|
| θ\* | 19.3° | 27.7° | 35.0° | **44.4°** | 46.4° | 60.3° |

In slipping runs: μ_k = tan θ − a/(g cos θ) (translation) and μ_k = 2 r φ̈ / (5 g cos θ) (rotation). The
two must agree; disagreement flags a marking or tracking error.

## 3. Test articles

| Item | Specification |
|---|---|
| Balls | The Ø25 mm solid steel balls intended for the tray: at least 2, labelled. Measure diameter (calipers) and mass (scale) and record them |
| Surfaces | Each candidate, on a 5 mm acrylic backing (the tray's structural plate):<br>1. bare acrylic as cut;<br>2. matte/abraded acrylic;<br>3.–5. up to three replaceable sheets (e.g. thin rubber, cork, anti-slip film), attached as on the tray |
| Surface record | Material, thickness (adds to the pivot offset h_p), attachment method, cleaning procedure |
| Markers | On each ball, two small matte dots on one great circle, 90° apart, contrasting colour, ≤ 3 mm. Dots touch the surface once per revolution, so compare marked and unmarked balls (§6, check 3) |

## 4. Measurement system (translation and rotation, synchronised)

- **One side camera captures both translation and rotation in the same frames.** Synchronisation is
  intrinsic: no second sensor is needed.
- **Camera axis:** perpendicular to the rolling plane, ball centre in focus, at least 0.25 m of track
  in view.
- **Frame rate:** ≥ 120 fps (240 fps preferred). Exposure ≤ 1 ms. Fixed focus and fixed exposure.
- **Frame timing:** verify with a running clock or an LED blinking at a known rate in view. Record
  the true frame interval.
- **Scale:** a ruler in the plane of the ball centre, parallel to the track.
- **Lighting:** diffuse and flicker-free. Steel is specular, so avoid point sources that make
  highlights look like markers.
- **Tracking output per run** (template `templates/p1_track.csv`): columns t_s, x_m (ball-centre
  travel along the incline), phi_rad (marker angle about the ball centre, unwrapped).
  - Rotation is atan2 of the marker position relative to the tracked ball centre.
  - With two dots, use whichever is visible and correct for the 90° offset.
- **Tracking tool (decided: hybrid, §4a):** pilot clips are tracked manually first. The automated
  tracker (`tools/p1_track.py`) is used for the full sweep only if it agrees with the manual pilot
  tracks.

### 4a. Pilot validation (hybrid tracking workflow)

1. **Pilot clips:** record at least 3 before the sweep:
   - one clearly rolling (≈ 20°);
   - one clearly slipping (well above the expected onset);
   - one with an unmarked ball.
2. **Manual tracking:** track ≥ 20 frames of each in a video-analysis program. For each frame, record
   the ball centre (x, y px), one marker (x, y px) and the frame number.
3. **Validate from the manual tracks:**
   - **scale:** the ruler length in px;
   - **frame timing:** LED or clock versus frame count;
   - **centre tracking:** repeat one clip, and the two manual tracks should agree within 1 px;
   - **marker unwrapping:** φ is monotonic without 2π jumps;
   - **signs:** on the rolling clip, x (down-slope) and r φ increase together. This sets `phi_sign`
     and `track_axis`.
4. **Automated tracker:** set its parameters (`TrackParams` JSON: fps, px_per_m, ROI, ball grey
   window, marker colour and tolerance, track axis, phi_sign) from the pilot clips. Run it on the same
   clips.
5. **Acceptance of the automated tracker:**
   - RMS difference from the manual track ≤ 0.3 mm in x and ≤ 2° in φ;
   - identical rolling/slipping classification on all pilot clips.

   If this fails, track the sweep manually.
6. **Sweep cross-check:** re-track manually a random ≥ 10 % of sweep runs (at least one per angle
   near onset). Report the agreement.
7. **Records:** raw videos are never edited. Manual tracks, tracker parameters and tracker outputs are
   kept side by side as the audit trail.

The tracker has been checked only on **synthetic** frames (`tools/test_tools.py`), not on real video.
Synthetic checks are not measured validation.

## 5. Procedure

1. Clamp the surface sample on the incline board. Clean the ball and surface with the recorded
   agent; wait for it to dry.
2. Record in `runs.csv` (template `templates/p1_runs.csv`): surface ID, thickness, ball ID and
   marking, temperature, humidity, date.
3. Set θ = 20°. Measure θ with the inclinometer **on the sample surface** beside the track.
4. Place the ball at the start line against the release gate. The gate must release it from rest
   without spin (lift straight up or drop away).
5. Start recording and release. Record at least 0.25 m of travel. Stop the ball in a soft catch.
6. Repeat 5 times at this angle.
7. Increase θ by 2°. Once slipping appears, refine with 0.5° steps between the last all-rolling angle
   and the first all-slipping angle.
8. Continue two coarse steps past onset, for μ_k.
9. Repeat on a second day and with the second ball.
10. Reference cases each session:
    - one angle well below onset (must roll);
    - one well above (must slip).

## 6. Analysis (`tools/p1_analysis.py`)

1. **Per run:** fit x(t) and φ(t) with constant-acceleration quadratics. The slip-velocity growth is
   d(v_s)/dt = a − r φ̈, with its standard error from both fits.
2. **Classification:** **slipping** if the 95 % interval of d(v_s)/dt lies above 0, otherwise
   **rolling**.
3. **Per angle:** all-rolling, all-slipping, or mixed (reported as the transition band).
4. **Results:**
   - θ\* = midpoint between the last all-rolling and the first all-slipping angle;
   - μ_s = (2/7) tan θ\*, **lower bound = (2/7) tan (last all-rolling angle)**;
   - μ_k two ways;
   - γ_eff.
5. **Checks:**
   1. The two μ_k estimates agree within their spread.
   2. The reference angles classify correctly.
   3. γ_eff of marked and unmarked balls agree within 1 %.

The script was verified only on **synthetic** data generated from the physics above (tests in
`tools/test_tools.py`). No measured data exist yet.

## 7. Uncertainty budget

| Source | Effect on μ_s |
|---|---|
| Angle reading ±0.1° | ±0.0007 at 35°; ±0.0010 at 44° |
| Angle bracket 0.5° | ±0.0019 at 35°; ±0.0025 at 44° (half-bracket) |
| Slip detection: v_s resolution ≈ 5 mm/s over a ≈ 0.4 s run | ≈ 0.0005 in μ, negligible |
| Rotation tracking, marker-angle noise ≈ 1° per frame at 240 fps | Averaged by the quadratic fit; included in the fitted standard error |
| Frame timing | Measured in §4; a 1 % error scales a and φ̈ equally, so slip classification is unaffected |
| Run-to-run, ball-to-ball, day-to-day | **Dominant.** Estimated from the repeats; report mean, standard deviation and the **lower bound** |

**Limitations:**
- The normal load is constant within a run (m g cos θ, 0.3–0.6 N over 20°–60°). On the tray it varies
  (simulated N/m 2–10 m/s², i.e. 0.13–0.64 N), and friction may depend on load.
- Slip on the tray is caused by fast accelerations, not steep static tilts.
- Wear and contamination change μ over time: repeat after long sessions.

## 8. Rolling resistance (separate)

- At 0.5°–3°: a = γ g (sin θ − c_rr cos θ). The intercept of a against sin θ gives c_rr (break-away
  angle θ₀ = atan c_rr).
- A soft surface can raise μ_s but also c_rr, which behaves like a deadband.
- Choose the surface that meets the acceptance target (μ_s lower bound ≥ 0.28, provisional) with the smallest c_rr.

## 9. Cross-check (direct sliding)

- Three identical steel balls fixed so they cannot rotate, under a light sled loaded so each carries
  about one ball weight.
- Tilt until it slides: μ_s = tan θ_slide.
- Agreement within the run-to-run spread supports §6.

## 10. Later, on the assembled tray (after stationary balancing works)

- Tilt-acceleration steps of increasing size with the ball at a known position.
- Detect slip from the top camera plus marker rotation.
- Compare with the friction demand the experimental model predicts at onset.

## 11. Outputs and the decisions they resolve

| Output | Decision |
|---|---|
| μ_s lower bound per surface | **Surface choice.** Target ≥ 0.28 (provisional). A surface between 0.2 and 0.28 is usable only with command shaping and a rerun of the validity study at the measured value |
| Whether any surface reaches ≥ 0.28 | **Whether command shaping stays mandatory** for option B (the option-B check showed unshaped control needs up to 0.236) |
| Surface thickness | Pivot offset h_p in the experimental model |
| c_rr, γ_eff | Experimental-model terms |
| Marker effect | Whether marked balls can be used on the tray |

**Data:** `prototype/experiments/YYYY-MM-DD_P1_friction_<surface>/raw/` holds the unedited videos,
`runs.csv` and the track files. Every value is labelled *measured*.
