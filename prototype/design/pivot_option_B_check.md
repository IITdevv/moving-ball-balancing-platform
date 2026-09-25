# Pivot option B: focused offset check before freezing (2026-09-24)

**Decision (accepted 2026-09-24):**
- Option B (custom low-profile fork, 2 mm pocket) is the primary first-build pivot.
- Option C (recessed gimbal, flush cap) is the higher-fidelity upgrade.
- Option A only if simplicity outweighs model fidelity.

**Check:** the B range h_p = **10.8, 11.3, 11.9 mm** (fork half-width w = 6, 8, 10 mm, bare acrylic),
with h_p = 0 and 10 mm as reference.
- Setup: experimental offset model inside the frozen engine, controllers, scenarios and noise; both
  servo models.
- Scenarios: the most demanding valid ones of `sim-v1.0`:
  - S1d: largest regulation offset;
  - S2 circle;
  - S5b: dropped frames;
  - S4 S-curve and S4 trapezoid carriage moves.
- Controllers: LQR-kf, LQR-kf+FFp, with and without command shaping.

**Reproduce:** `.venv/bin/python prototype/design/pivot_B_sensitivity.py` →
`results/pivot_B_sensitivity/` (`runs.csv`, `summary.json`). Simulation with assumed parameters.

## Results

| h_p [mm] | 0 | 10 | **10.8** | **11.3** | **11.9** |
|---|---|---|---|---|---|
| Failures (22 runs) | 0 | 0 | 1 | 1 | 2 |
| Failed runs | — | — | S4 trapezoid, LQR-kf+FFp, 2nd-order servo: slip | same | + S4 S-curve, LQR-kf, 2nd-order servo: slip |
| **Unshaped:** max μ_req / margin to μ_s = 0.2 | 0.120 / 0.080 | 0.198 / **0.002** | 0.214 / −0.014 | 0.224 / −0.024 | 0.236 / −0.036 |
| **Shaped (+SR):** max μ_req / margin | 0.082 / 0.118 | 0.129 / 0.071 | 0.133 / 0.067 | 0.135 / 0.065 | 0.138 / **0.062** |
| Min N/m, unshaped / shaped [m/s²] | 3.47 / 5.06 | 3.56 / 5.11 | 3.57 / 5.11 | 3.57 / 5.11 | 3.58 / 5.11 |
| S4 S-curve peak, LQR-kf+FFp (1st / 2nd-order) [mm] | 5.29 / 5.82 | 6.19 / 6.97 | 6.29 / 7.09 | 6.35 / 7.16 | 6.43 / 7.26 |
| S4 S-curve peak, LQR-kf+FFp+SR [mm] | 6.77 / 7.35 | 7.98 / 8.77 | 8.10 / 8.90 | 8.17 / 8.99 | 8.26 / 9.10 |
| Worst / median peak change vs h_p = 0 | — | +20 % / +6 % | +22 % / +4 % | +23 % / +5 % | +25 % / +6 % |

The contact margin (min N/m) is unaffected in this range. Regulation (S1d), tracking (S2) and dropout
(S5b) peaks change by ≤ 1.5 mm.

## Conclusion

- **Option B is acceptable with command shaping.** Across 10.8–11.9 mm there are no failures, the
  friction demand stays ≤ 0.138 (margin ≥ 0.06 to the assumed μ_s), and the contact margin is unchanged.
  The cost is about 1.3–1.8 mm more peak displacement in the carriage move than `sim-v1.0`.
- **Unshaped control is not valid with option B at the assumed μ_s = 0.2.** The trapezoid move slips
  from 10.8 mm and the S-curve move at 11.9 mm, both with the bounded-acceleration servo. Even
  h_p = 10 mm leaves only 0.002 of margin.
  - If P1 measures a lower bound of μ_s ≥ 0.28, unshaped operation regains margin (0.236 < 0.28).
  - Until then, **+SR is mandatory** on hardware. This is already the planned first controller
    (LQR-kf+SR).
- A smaller fork (w = 6 mm, h_p = 10.8 mm) is preferred to w = 10 mm (11.9 mm): it is the only B
  variant without the S4 S-curve slip, and it has the smallest peak increase.
- **Option C** (8.7–9.8 mm) remains the upgrade path if hardware shows sensitivity to h_p, or if C can
  be made accurately.

**Accepted:**
- Option B with a compact fork (w ≈ 6–8 mm).
- The pivot offset is minimised subject to manufacturability and clearance; about 10.8–11.3 mm is
  accepted with command shaping.
- +SR is mandatory unless P1 justifies revisiting.
- The built h_p is measured and entered in the experimental model.
