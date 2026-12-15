# E1: coordinated transport (result)

**Status:** research result, 2026-09-24. **Python-only**. Pre-registered in `e1_plan.md` (commit
`aba3128`, before the run).

**Reproduce:** `.venv/bin/python research/e1_transport.py` → `research/results/e1/`.

## Primary scenario: S4 S-curve at 2 m/s², 0.4 m out and back

| Measure (1st / 2nd-order servo) | R1: LQR-kf+FFp+SR (reference) | J: joint transport +SR | F: J + friction filter | R0: LQR-kf+FFp (context) |
|---|---|---|---|---|
| Peak ball displacement [mm] | 6.77 / 7.35 | **7.32 / 7.73** (+8 % / +5 %) | = J | 5.29 / 5.82 |
| RMS ball displacement [mm] | 2.75 / 2.95 | 2.80 / 2.98 | = J | 2.13 / 2.25 |
| RMS tilt [°] | 4.24 / 4.40 | **4.04 / 4.15** (−5 % / −6 %) | = J | 4.05 / 4.18 |
| RMS tilt rate [°/s] | 34.9 / 37.1 | 32.6 / 34.2 | = J | 33.0 / 34.8 |
| Lateness of the two moves [s] (limit 0.057 s) | 0 / 0 | **1.37 and 2.58** | = J | 0 / 0 |
| Final carriage error [mm] | 0 | 0.47 / 0.49 | = J | 0 |
| Peak carriage correction [mm] | — | 6.4 / 6.7 | = J | — |
| Max μ_req / min N/m | 0.023 / 9.71; 0.024 / 9.13 | 0.020 / 9.65; 0.020 / 9.23 | = J (filter never active) | 0.022; 0.020 |
| Failures | none | none | none | none |

## Pre-registered decision rule (vs R1, both servo models)

| Criterion | J | F |
|---|---|---|
| (a) Peak ball displacement ≥ 20 % lower, or RMS tilt ≥ 20 % lower | **Not met:** peak +8 % / +5 %; RMS tilt −5 % / −6 % | Not met (identical) |
| (b) Lateness ≤ 57 ms per move, final error ≤ 1 mm | **Not met:** 1.37 s and 2.58 s late (final error 0.47–0.49 mm is met) | Not met |
| (c) μ_req not > 10 % higher, N/m ≥ 2, no added failures | Met | Met |

**Verdict: not useful for transport** (J and F), in the tested form.

## Secondary scenarios

- **S4 S-curve at 1 m/s²:**
  - J peak ball 4.12 / 4.26 mm, against R1 4.12 / 4.26 (equal).
  - RMS tilt −6 %.
  - Lateness 1.46 / 2.50 s.
- **S4 trapezoid:**
  - J peak 13.2 / 13.7 mm, against R1 11.4 / 12.2 (worse).
  - RMS tilt −6 %.
  - Lateness 1.47 / 2.78 s.
  - Correction up to 11.9 mm.

## Why

1. **No correction authority when it matters.** During the acceleration phases, the planned profile
   already uses the full 2 m/s², so the correction has no headroom exactly when the ball is disturbed.
   Preview feedforward already cancels most of the disturbance; this was stated in advance.
2. **Slow return to the plan.** The joint LQR weights (from E2, not retuned, as pre-registered)
   penalise carriage error only lightly (X_c ≤ 0.15 m scale). The carriage correction therefore
   returns to the plan slowly: within 1 mm and 5 mm/s only 1.4–2.8 s after each planned move ends.
   This is the dominant failure: it lengthens transport, the constraint E1 was meant to protect.
3. The small tilt-effort saving (5–6 %) is real but far below the 20 % threshold. It comes with a
   slightly larger ball excursion.

## Consequences

- **For the moving-platform application as specified**, the verified `sim-v1.0` architecture (planned
  S-curve + LQR-kf + preview feedforward, with +SR on hardware) remains the better choice.
- **Where coordinated control helped** was capture and recovery (E2/E2c: +25 % / +36 % envelope, faster
  settling), at a friction cost. It did not help transport under full-authority planned profiles.
- **A transport-specific joint design** is a separate question and would need its own pre-registration:
  - weights that make carriage tracking fast;
  - plan headroom, e.g. a 1.6 m/s² plan so that corrections have authority.
  E1's result stands as recorded.
