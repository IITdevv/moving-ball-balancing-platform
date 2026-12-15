# E2d: capture envelope vs friction limit (result: the map could not be produced as intended)

**Status:** research result, 2026-09-24. **Python-only**. Pre-registered in `e2d_plan.md` (commit
`bcee34d`) as a mapping experiment with no pass rule. E2, E2c and E2b are unchanged; E2's criterion
is not reinterpreted.

**Reproduce:** `.venv/bin/python research/e2d_tradeoff.py` → `research/results/e2d/`.

![E2d](results/e2d/e2d_tradeoff.png)

## Measured (captured runs up to the envelope)

| μ_limit | Servo | Envelope [m/s] | Settling at the envelope / median [s] | Peak carriage displacement [mm] | Peak tray angle [°] | Min N/m [m/s²] | **Peak realised μ_req** | Limiter active, max / mean [% of 20 ms control decisions] | Rolling/contact failures |
|---|---|---|---|---|---|---|---|---|---|
| 0.08 | 1st | 0.75 | 1.06 / 0.62 | 178 | 15.0 | 7.47 | **0.138** | 8.0 / 3.1 | none (rim only above the envelope) |
| 0.08 | 2nd | 0.75 | 1.07 / 0.62 | 178 | 15.0 | 4.05 | **0.140** | 8.0 / 3.1 | none |
| 0.10 | 1st | 0.75 | 1.06 / 0.60 | 178 | 15.0 | 7.47 | 0.143 | 5.0 / 2.0 | none |
| 0.10 | 2nd | 0.75 | 1.06 / 0.60 | 179 | 15.0 | 4.05 | 0.146 | 5.0 / 2.0 | none |
| 0.12 | 1st | 0.75 | 1.06 / 0.60 | 178 | 15.0 | 7.47 | 0.143 | 4.0 / 1.1 | none |
| 0.12 | 2nd | 0.75 | 1.06 / 0.60 | 179 | 15.0 | 4.05 | 0.146 | 4.0 / 1.2 | none |
| 0.15 (E2b ref.) | 1st | 0.75 | 1.06 / 0.60 | 178 | 15.0 | 7.47 | 0.143 | 0.5 / 0.04 | none |
| 0.15 (E2b ref.) | 2nd | 0.75 | 1.06 / 0.60 | 179 | 15.0 | 3.90 | 0.146 | 0.5 / 0.04 | none |

Tilt-only reference (E2c): 0.60 / 0.55 m/s at a peak μ_req of 0.077 / 0.156.

## Finding

**The one-step filter does not enforce the friction limit.** With μ_limit = 0.08, the realised peak
is still 0.138–0.140, although the limiter acts on up to 8 % of the 20 ms control decisions. The envelope is therefore flat
(0.75 m/s) across all budgets.
- **This is not evidence that capture is free of friction cost.** The limit was never realised, so
  the intended "envelope vs allowed μ" map was not produced.

**Why (traced in one run, v₀ = 0.60 m/s, μ_limit = 0.08, 1st-order servo):**
- The filter is active from t = 0.06 s onward.
- Yet the tilt ramps on from −6.5° to −15° and the carriage acceleration stays at 1.87 m/s².
- The realised μ rises to 0.135 at t = 0.22 s.

As pre-registered, the filter scales only the **change** of each command, over a 20 ms look-ahead:
- the tilt candidate with λ = 0 is "slow down as fast as the shaper allows", which still moves;
- the carriage candidate with λ = 0 keeps the already-applied acceleration.

With rate-limited actuators (tilt shaping, discrete carriage jerk), the demand at t is set by
commitments made several steps earlier. A one-step, change-scaling constraint cannot undo them.

**Physical reading:** the realised peak (≈ 0.14) matches the quasi-static value for full tilt plus
the carriage's acceleration, 0.4 × (1.81 + 0.714 × 1.87 cos 15°)/9.81 ≈ 0.13, plus rotation terms.
Enforcing a lower budget requires limiting how far the tilt and carriage are *allowed to build up*,
not only how fast they change.

## What would produce the map (not run; would need its own pre-registration)

**E2e:** replace the one-step check with a **horizon (viability) constraint**. Accept a command only
if, from the resulting state, the rate-limited actuators can be brought back to rest without the
predicted μ_req exceeding the limit:
- a braking look-ahead of about 0.2–0.3 s through the shaper and jerk limits;
- or a small constrained MPC.

The same budgets (0.08–0.15) and the same scenario would then map envelope against *realised*
friction.

_Note (2026-09-24): limiter/filter activity is counted per 20 ms control decision (the number of controller updates), not per 1 ms integration step. The wording in the results documents was clarified accordingly; no number changed. The pre-registered plans are left as committed._
