# Pivot-mount alternatives for the stationary tray (for design review)

**Status:** 2026-09-24. **Decision (accepted):**
- **Option B is the primary pivot design.**
- **Requirement:** minimise the pivot offset subject to manufacturability and tilt clearance. About
  10.8–11.3 mm is accepted for option B with command shaping (see `pivot_option_B_check.md`). The
  earlier ≤ 10 mm figure is no longer a hard target.
- **Command shaping is mandatory** for option B unless P1 friction measurements justify revisiting.
- **Option C** is a possible later refinement, only if experiments show that a smaller offset
  materially improves real performance.
- **Option A** only if simplicity becomes more important than model fidelity. All dimensions are assumptions
(`params_pivot_mounts.json`) and must be re-checked against the actual joint, bearings and machining.

**Reproduce:** `.venv/bin/python prototype/design/pivot_mount_options.py` → `results/pivot_mounts/`
(`pivot_mounts.csv`, `.json`, `.png`).

## What the choice changes

The pivot offset h_p is the distance from the gimbal cross centre up to the ball contact surface.
`sim-v1.0` assumes h_p = 0. The experimental model (`prototype/model/exp_model.py`) and the
pivot-offset study show that h_p mainly increases the carriage-move excursion and the friction
demand of unshaped control (target h_p ≤ 10 mm; above 15 mm unshaped control slipped).

**New constraint found here: tilt clearance sets h_p, not just the stack of parts.**
- The base-fixed fork holds the outer (α) axis pins at y = ±w.
- When the tray tilts about its x-axis (β), the plate above those bosses comes down by about
  w sin β.
- At the ±17° stops that is 1.8–2.9 mm for w = 6–10 mm.
- The whole moving side (plate, hub or cap) must be raised by that amount, plus clearance.

All values below include **≥ 1 mm clearance over the full ±17° × ±17° range**. A layout drawn without
this check interferes by 1.7–3.4 mm.

![pivot mounts](results/pivot_mounts/pivot_mounts.png)

## The three options

| | **A: commercial miniature U-joint under a hub plate** | **B: custom low-profile gimbal fork fixed to the plate underside** | **C: gimbal recessed in a central hole, flush cap** |
|---|---|---|---|
| Concept | Off-the-shelf joint; its upper hub is bolted to a Ø60 × 3 mm hub plate under the tray | Plate-side fork with pin bosses screwed or bonded to the plate underside; optional 2 mm pocket (Ø40) above the cross | Ø36 mm through-hole at the centre; cross sits inside the plate thickness; 1.5 mm cap flush with the surface; support ring below |
| **h_p, bare acrylic** | **17.6 mm** (needs yoke-face offset e ≥ 9.6 mm; 14 mm as first drawn interferes) | No pocket: **12.8 / 13.3 / 13.9 mm** (w = 6 / 8 / 10 mm). 2 mm pocket: **10.8 / 11.3 / 11.9 mm** | **8.7 / 9.2 / 9.8 mm** (w = 6 / 8 / 10 mm) |
| h_p with a 1 mm surface layer | 18.6 mm | +1 mm on each | 9.7 / 10.2 / 10.8 mm (the layer must also cover the cap) |
| Meets h_p ≤ 10 mm? | No | No (closest: 10.8 mm with pocket, w = 6) | **Yes** for bare acrylic; with a 1 mm layer only if w ≤ 6 mm |
| Vertical clearance at ±17° | 1.0 mm (by design) | 1.0 mm | 1.0 mm; arm-to-hole-wall 6.3–9.8 mm |
| Plate-side rod brackets (joint centres at pivot height) | 12.6 mm below the plate | 7.8–8.9 mm (no pocket), 5.8–6.9 mm (pocket) | 3.7–4.8 mm |
| Moving fork swing below the cross at the stops | built into the joint | 5.6–6.7 mm (fixed-fork base must sit lower) | 5.6–6.7 mm |
| Joint articulation needed | Compound angle **23.9°** at the (±17°, ±17°) corner (21.1° at ±15°). The commercial joint must be rated beyond ≈ 25° | Each gimbal axis ±17° (independent pins); fork geometry checked above | Same as B |
| Tray support and stiffness | Ø60 hub spreads the load; plate intact | 3 mm local web in the pocket; fork footprint small (support radius ≈ 18 mm) | Centre hole removes material where bending is highest; needs the support ring; cap seam at the most-used region |
| Corner slope estimate (ball + 1.6 g self-load, strip model) | 0.10–0.14° | 0.13–0.18° | 0.11–0.15° |
| Tray CoM above the pivot / gravity torque at 15° (plate) | 15.1 mm / 0.012 N·m | 8.2–11.4 mm / 0.006–0.009 N·m | 6.2–7.3 mm / 0.005–0.006 N·m |
| Manufacturing | **Low**: buy the joint; cut a hub plate | **Medium**: coaxial pin bores (reamed), fork machining or strong printing, optional CNC pocket, threaded inserts | **High**: concentric counterbore in acrylic, flush cap within ≈ 0.05 mm (a step is a bump the ball feels), cross inside 5 mm |
| Assembly and maintenance | Easy: four screws; joint replaceable | Moderate: pin alignment, shims for play; fork removable with the plate | Hard: cap removal to service; surface layer must bridge the seam |
| Cost (order of magnitude, not quotes) | $15–50 | $30–100 | $60–200 |

## Predicted effect on the simulated behaviour

Interpolated from the pivot-offset study (full model, frozen controllers and scenarios). Simulation
only.

| | h_p (bare) | S4 peak, LQR-kf+FFp (1st-order servo) | S4 peak, LQR-kf+FFp+SR | Max friction demand, unshaped (2nd-order servo) | Max friction demand, shaped |
|---|---|---|---|---|---|
| `sim-v1.0` | 0 | 5.3 mm | 6.8 mm | 0.12 | ≤ 0.05 |
| A | 17.6 mm | 7.3 mm | 9.2 mm | **0.23 (> 0.2)** | 0.09 |
| B, pocket, w = 8 | 11.3 mm | 6.4 mm | 8.2 mm | 0.20 | 0.07 |
| C, w = 8 | 9.2 mm | 6.1 mm | 7.9 mm | 0.18 | 0.07 |

- With **command shaping (+SR)**, every option keeps the friction demand ≤ 0.1 and stays valid. Only
  the carriage-move excursion grows, by 1.0–2.4 mm over `sim-v1.0`.
- **Without shaping**, option A (and B without a pocket) exceeds the assumed μ_s = 0.2.

## How each option departs from the `sim-v1.0` geometry

`sim-v1.0` assumes:
1. h_p = 0 (pivot in the contact plane);
2. rod joints in the pivot plane;
3. tray CoM 1.3 mm **below** the pivot (Stage 5 sizing).

All three options:
- need h_p in the experimental model (`exp_model.pivot_offset`);
- keep assumption 2 by using brackets of the listed length;
- put the tray CoM **6–15 mm above** the pivot. The resulting gravity torque (≤ 0.012 N·m at the plate,
  ≤ 0.006 N·m at a 40 mm horn) is small against the 0.35 N·m requirement. It is destabilising, so it
  belongs in the experimental tray properties.

The frozen model is not changed. Each built option is represented by `exp-v0.x` with the *measured*
h_p and tray mass properties.

## Observations for the decision

1. **The 10 mm target is reachable only with option C, or nearly (10.8–11.9 mm) with B plus a 2 mm
   pocket.** A realistic commercial joint (A) lands at 17–19 mm, so command shaping becomes mandatory.
2. **The fork width w matters** (about 0.6 mm of h_p per 2 mm of w). A compact cross (w ≈ 6–8 mm) helps
   B and C.
3. **The plate may be more compliant than the deadband target.** The rough strip estimate gives
   0.10–0.18° corner slope under the ball plus a dynamic self-load. It neglects the rim, which
   stiffens the edges, so it is an upper-side indication, not a result.
   - Add a plate-deflection check (dial gauge, ball and weights at the corners) to the calibration
     plan.
   - Consider underside ribs away from the rods and fork, or a larger support radius.
4. **A trade to weigh:**
   - B with a pocket is a middle path: medium effort, h_p ≈ 11 mm, 3 mm local web.
   - C meets the target but moves complexity and a surface seam to the tray centre.
   - A is the fastest route to a working stationary tray, at a larger model mismatch and with +SR
     required.

## Questions for review

1. Which option (or which order: e.g. A for early bench balancing, then B or C)?
2. For B or C, is a compact custom cross (w ≈ 6–8 mm, Ø3 mm pins) acceptable to make?
3. Should the plate-deflection test be added to the calibration plan now?
