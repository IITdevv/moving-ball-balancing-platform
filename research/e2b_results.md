# E2b: friction-aware joint controller (result)

**Status:** research result, 2026-09-24. **Python-only**; simulation with assumed parameters.
Pre-registered in `e2c_e2b_plan.md` (commit `ef718c2`, before the run). E2 remains **mixed**, and
E2c's verdict is unchanged.

**Reproduce:** `.venv/bin/python research/e2c_e2b_capture.py e2b` → `research/results/e2b/`.

**Setup:**
- Scenario and checks as in E2/E2c, with the two-frame start for all controllers.
- R = tilt-only LQR-kf+SR.
- A = original joint LQR+SR (the unconstrained reference).
- F = the same joint LQR+SR plus the predictive friction filter:
  - explicit constraint μ_req ≤ 0.15 (0.75 μ_s) and N/m ≥ 2;
  - the tilt change is reduced first, then the carriage change;
  - no weights retuned.

## Results

| Measure (1st / 2nd-order servo) | R: tilt only | A: joint LQR | **F: friction-aware** |
|---|---|---|---|
| Capture envelope [m/s] | 0.60 / 0.55 | 0.75 / 0.75 | **0.75 / 0.75** |
| Max μ_req, captured runs | 0.077 / 0.156 | 0.143 / 0.146 | **0.143 / 0.146** |
| Min N/m, captured runs [m/s²] | 6.42 / 3.20 | 7.47 / 3.60 | **7.47 / 3.90** |
| Failures (all above the envelope) | rim only | rim only | rim only |
| Filter activity (fraction of 20 ms control decisions) | — | — | ≤ 0.5 % (one run at 0.40 m/s); 0 elsewhere |

F is **identical to A** except where the filter acted once, at 0.40 m/s with the 2nd-order servo.
There it lowered μ_req from 0.119 to 0.110 and raised min N/m from 3.60 to 3.90 m/s².

**Secondary measures (pre-registered):**
1. Retention of the envelope advantage (F − R)/(A − R): **100 %** (both servo models).
2. Retention of the settling advantage at matched speeds: 100 % (identical settling times, e.g.
   0.73 s vs R's 1.10 s at 0.60 m/s, 1st-order).
3. Max μ_req vs the design budget 0.15: 0.143 / 0.146, within budget. Min N/m 7.47 / 3.90, above 2.
4. μ_req at matched speeds: as for A in E2c. Equal to R up to 0.40 m/s; higher from 0.45 m/s, where
   R saturates at the 15° tilt limit (0.077).
5. Filter activity: ≤ 0.5 % of the 20 ms control decisions.

## Pre-registered primary criteria (the E2 rule, unchanged)

| Criterion, both servo models | F vs R |
|---|---|
| Envelope ≥ +20 % | Met: +25 %, +36 % |
| No added failures | Met |
| Max μ_req not > 10 % worse | **Not met with the 1st-order servo** (0.143 vs 0.077, +86 %); met with the 2nd-order servo (0.146 vs 0.156, −7 %) |

**Verdict: mixed**, the same classification as A.

## What E2b shows

1. **Once the start-up is fair, the unconstrained joint LQR already respects the physical budget.**
   Its max μ_req (0.143–0.150) stays below μ_design = 0.15, and contact is kept with margin. E2's
   high value (0.178, 2nd-order servo) came with the zero-velocity start-up, not with the allocation.
2. **The remaining friction difference against tilt-only cannot be removed by allocation without
   giving up capture.** Friction demand follows the ball's relative deceleration, whichever actuator
   produces it. Tilt-only stops at the 15° tilt authority (μ = 0.077). The coordinated controller
   uses the carriage's extra deceleration to catch faster balls, and that deceleration costs friction.
   So the pre-set friction criterion (≤ +10 % of the tilt-only maximum), combined with a ≥ 20 % larger
   envelope, asks for faster capture without more deceleration. This is structurally unattainable in
   this scenario for any controller, as stated in the plan before the run. The criterion is not
   changed; it is reported as not met.
3. **The predictive filter works as designed**, as its tests confirm: it lowers realised demand when
   the budget binds. In this scenario the budget rarely binds.

## Possible follow-ups (none run; each would be a new pre-registered experiment)

- **E2d, trade-off map:** run F with tighter budgets (e.g. μ_design = 0.08, 0.10, 0.12) to measure
  how much envelope is lost per unit of friction budget. This maps the physics; it is not a way to
  pass E2's rule after the fact.
- **E1, coordinated transport (next in the agreed order):** carry over two lessons:
  - use the two-frame start;
  - keep the friction filter in the loop. The carriage's own acceleration during transport is a
    sustained friction load, so the budget is more likely to bind there than in capture.
