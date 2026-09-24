# Protocol P3: tray flatness and stiffness (draft for review)

**Status:** procedure only; nothing measured. Added because a rough strip estimate gives 0.10–0.18°
of corner slope under the ball plus dynamic self-load (`prototype/design/pivot_mount_options.md`).
That is the same order as the 0.1° plate-deadband target (`stationary_tray_layout_v2.md` §4.5), so
tray compliance could bias ball drift, angle calibration and the camera-to-plane mapping.

## 1. What is measured

On the assembled stationary tray (pivot option B, rods connected, servos powered and holding level):

1. **Flatness:** the unloaded height map of the contact surface. Reported as peak-to-valley and the
   largest local slope between neighbouring points.
2. **Load-induced deflection:** under the ball and extra weights at the centre, near each corner and
   at the edge midpoints. Each deflection field is split into:
   - a **rigid tilt** (best-fit plane): compliance of the servos, linkage, ball links and pivot,
     including backlash;
   - **plate bending** (the residual): local slope at the load point.
3. The same with the **replaceable surface layer** installed.

## 2. Acceptance targets (provisional)

| Quantity | Target | Basis |
|---|---|---|
| Unloaded local slope (flatness) | ≤ 0.1° (≤ 0.17 mm per 100 mm) | Plate-deadband target |
| Plate-bending slope at the load point, 1× ball weight (0.63 N) | ≤ 0.05° | Half the deadband budget, leaving the rest for the servo |
| Rigid tilt under 1× ball at a corner | ≤ 0.05° | Same |
| Both, under 2× ball weight (surrogate for dynamic contact force, N/m up to about 2 g in simulation) | ≤ 0.1° | Deadband target |
| Repeatability (3 repeats) | ≤ 0.01 mm per point | Dial-indicator resolution |

If a target is missed:
- stiffen (underside ribs clear of the rods and fork, or a thin frame), enlarge the support radius, or
  change plate material;
- or, if the effect is small and repeatable, carry it in the experimental model as a position-dependent
  tilt bias and a compliance.

## 3. Equipment (requirements)

| Item | Requirement |
|---|---|
| Dial indicator (or displacement probe) | Resolution ≤ 0.01 mm; light spring force, recorded (it loads the plate too) |
| Indicator stand | Rigid, fixed to the **base plate**, so the measurement is relative to the base; height-gauge style to move between grid points |
| Grid template | 5 × 5 points at 40 mm pitch (x, y = −80, −40, 0, 40, 80 mm), marked on a removable overlay |
| Weights | The Ø25 mm steel ball (0.63 N) and a second 0.63 N weight with a small contact foot; masses measured |
| Inclinometer (optional cross-check) | ≤ 0.05° resolution, for the rigid tilt |
| Environment | Record temperature; let acrylic settle at least 1 h after handling or clamping |

With 40 mm spacing, a 0.01 mm reading error is a slope error of ±0.014°.

## 4. Procedure

1. Command the tray level and let the servos hold (powered, as in operation). Record the commands and
   the supply voltage.
2. **L0:** measure the 25-point height map with no load. Repeat 3 times, lifting the indicator between
   passes.
3. **Load cases**, each at 1× and 2× ball weight, 3 repeats:
   - L1: centre;
   - L2–L5: corners at (±70, ±70) mm;
   - L6–L9: edge midpoints at (±70, 0) and (0, ±70) mm.
   Place the load, wait 30 s, then measure the full map.
4. Repeat L0, L1 and L2–L5 with the surface layer installed (record its type and thickness).
5. **Optional preload check:** command ±10° about each axis and back to level, then re-measure L0
   (return repeatability, backlash).

## 5. Analysis (`prototype/experiments/tools/p3_analysis.py`)

- Flatness: fit a plane to L0; report the residual peak-to-valley and the largest adjacent-point slope.
- For each load case: Δz = z − z_L0 at every grid point.
  - Fit a plane to Δz. Its gradient is the **rigid tilt** (deg).
  - Fit a quadratic surface to the residual. Its gradient at the load point is the **bending slope**
    (deg).
  - Compliance = slope / load (deg/N).
- Uncertainty: from the 3 repeats (standard deviation per point) and the indicator resolution.

## 6. Outputs and decisions

| Output | Used for |
|---|---|
| Flatness map | Zero-tilt calibration and a position-dependent bias in `exp-v0.x` |
| Rigid-tilt compliance (deg per N·m) | Linkage/servo stiffness term in the experimental model; cross-check with the P2 backlash |
| Bending slope per N at each position | Whether the plate must be stiffened before controller tuning |
| Layer vs no-layer difference | Whether the replaceable surface affects flatness or stiffness |

**Decisions resolved:** stiffening needed or not; whether pivot option B's support radius is
adequate; whether the surface layer is acceptable mechanically (friction is decided by P1).

## 7. Data

Raw readings go to `prototype/experiments/YYYY-MM-DD_P3_tray/raw/` (template:
`templates/p3_readings.csv`), unedited. Every value is labelled *measured*.
