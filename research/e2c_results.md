# E2c: capture with a fair estimator start-up (result)

**Status:** research result, 2026-09-24. **Python-only**; simulation with assumed parameters.
Pre-registered in `e2c_e2b_plan.md` (commit `1679ded`, before the run). The original E2 result
(`e2_results.md`) is unchanged and remains **mixed**.

**Reproduce:** `.venv/bin/python research/e2c_e2b_capture.py e2c` → `research/results/e2c/`.

**Only change from E2:** the two-frame start (`bbp_int/startup.py`), applied identically to every
controller:
- Frame 1: position only, neutral command.
- Frame 2: velocity from the two frames (σ_v ≈ 71 mm/s), then the standard Kalman update.

![E2 vs E2c](results/e2c/e2c_capture.png)

## Capture envelopes (largest entry speed with every lower speed captured)

| Controller (+SR) | E2, 1st / 2nd-order servo | **E2c, 1st / 2nd-order servo** |
|---|---|---|
| R: tilt only | 0.40 / 0.00 (0.15–0.35 contiguous) | **0.60 / 0.55** |
| B: hierarchical | 0.50 / 0.00 (0.15–0.35) | **0.75 / 0.70** (one slip at 0.75, 2nd-order) |
| A: joint LQR | 0.50 / 0.50 | **0.75 / 0.75** |

- **The fair start-up closed half of the gap to the no-lag bound.** It raises
  the tilt-only envelope by 50 % (0.40 → 0.60 m/s, 1st-order servo). The 0.80 m/s kinematic bound
  (tilt only, no lag) is now approached within 25 %.
- **The coordinated advantage did not come from the start-up.** A − R was 0.10 / 0.15 m/s in E2 and
  is **0.15 / 0.20 m/s in E2c** (ratio 1.5 and 1.3): *more* than all of it remains. The relative gain
  is +25 % / +36 %, against +25 % / +43 % in E2.

**Unshaped controllers:**
- With the first-order servo, the fair start makes them work: R 0.70, A and B 0.85 m/s.
- With the bounded-acceleration servo, all three lose contact from 0.30 m/s on (21 of 25 runs).
- Command shaping therefore remains necessary, consistent with the hardware decision.

## Pre-registered criteria (the E2 rule, unchanged)

| Criterion, both servo models | A: joint LQR+SR vs R | B: hierarchical+SR vs R |
|---|---|---|
| Envelope ≥ +20 % | **Met:** +25 % (0.60 → 0.75), +36 % (0.55 → 0.75) | Met: +25 %, +27 % |
| No added failures | **Met:** only rim failures above the envelope for both A and R | **Not met:** one slip (0.75 m/s, 2nd-order) |
| Max μ_req over captured runs not > 10 % worse | **Not met with the 1st-order servo:** 0.143 vs 0.077 (+86 %). **Met with the 2nd-order servo:** 0.146 vs 0.156 (−7 %) | Not met: 0.143 vs 0.077; 0.191 vs 0.156 (+22 %) |

**Verdict:**
- **A: mixed (unchanged class).** Envelope and failure criteria are met in both servo models; the
  friction criterion is met in one of the two.
- **B: not useful.** It adds a slip and increases friction.

## What the friction numbers mean

- **Matched speeds up to 0.40 m/s:** A and R use nearly the same friction (e.g. 0.056 vs 0.058 at
  0.35 m/s, 1st-order).
- **Above that, R's demand stops at 0.077.** That is exactly the quasi-static maximum at 15° tilt,
  (1 − γ) tan 15° = 0.0766: tilt-only capture is limited by **tilt authority**, not by friction.
- **A keeps braking harder** with the carriage's extra 1.43 m/s² and uses up to 0.143–0.147. That is
  close to the quasi-static value for the combined authority, 0.4 × 3.19 / 9.81 = 0.13, plus
  rotation terms.
- The friction increase is therefore the **physical price of the extra deceleration** that enlarges
  the envelope. This is the expectation stated in the plan: faster capture within the same tray
  needs more friction, whatever the controller.
- **Settling:**
  - At ≥ 0.40 m/s, A settles much faster than R (e.g. 0.60 m/s: 0.73 s vs 1.10 s; 0.50 m/s: 0.48 s
    vs 0.83 s).
  - At 0.30–0.35 m/s, R is faster (0.31–0.49 s vs 0.51–0.56 s).
  - Below that they are equal.

## Consequence for E2b

- The E2 friction increase was not a start-up artefact. It remains with a fair start.
- E2b, the friction-aware controller with the explicit budget μ ≤ 0.15 and N/m ≥ 2, runs next as
  pre-registered.
- Given the observed maxima (0.143–0.147 below the 0.15 budget), the filter may rarely bind in
  this scenario. That will be reported as found.
