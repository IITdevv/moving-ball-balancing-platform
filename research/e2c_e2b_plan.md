# E2c and E2b: pre-registered plan (written before either experiment was run)

Committed before any E2c or E2b simulation. The original E2 result (`e2_results.md`, classified
**mixed**) is not modified, and neither is its decision rule.

## Common to both

The E2 scenario is unchanged:
- entry x₀ = −80 mm, v₀ = 0.10–1.30 m/s in steps of 0.05, y = 0;
- 4 s runs, frozen full model, both servo models, the same 1 mm noise sequence;
- ideal carriage (level 0) with the same limits;
- the same failure checks (rim, contact loss N ≤ 0, slip μ_req > 0.2, travel);
- the same capture definition (within 5 mm of the centre for the last 0.5 s, carriage at rest).

**The only difference is the estimator start-up:** the two-frame start (`bbp_int/startup.py`), applied
identically to every controller.
- Frame 1: position only; neutral command (tray level, carriage still).
- Frame 2: the Kalman filter is initialised at frame 1 with velocity (y₂ − y₁)/T_s, corrected by the
  known applied acceleration (zero, because the command was neutral), then updated with frame 2.
- Only hardware-available measurements are used; the initial velocity noise is √2·σ/T_s ≈ 71 mm/s.
- A dropped frame restarts the wait.

**Primary criteria (the E2 rule, unchanged):** a coordinated controller is *useful* against the
tilt-only baseline if, under **both** servo models:
- the capture envelope improves by ≥ 20 %;
- max μ_req over captured runs is not > 10 % worse;
- no failures are added.

The envelope is the largest v₀ with every lower tested v₀ captured. Where a low-speed failure breaks
contiguity, the contiguous range from the lowest captured speed is also reported, as in E2.

## E2c: estimator start-up

- **Controllers:** R = tilt-only LQR-kf+SR; B = hierarchical+SR; A = joint LQR+SR. Unshaped R, B and A
  are also run for completeness.
- **Questions:**
  1. How much does fair start-up raise each envelope?
  2. How much of the E2 envelope difference (A − R) remains?
- **Reported:** A − R in E2 and in E2c, and the ratio (E2c difference / E2 difference). The primary
  criteria are applied to E2c exactly as to E2.

## E2b: friction-aware joint controller (with the E2c start-up)

- **Physical constraint (explicit):** rolling without slip with contact kept at every instant,
  μ_req(t) = |F_t|/N ≤ μ_design and N/m ≥ N_design.
  - μ_design = 0.75 μ_s = 0.15 (assumed μ_s = 0.2); N_design = 2 m/s².
  - The 25 % margin is set now, for model uncertainty. It is not a tuning parameter and will not be
    changed after the runs.
- **Physics behind the allocation:**
  - For a rolling ball, the quasi-static friction demand is
    μ_qs = (1 − γ)/γ · |relative acceleration| / (N/m) = 0.4 |ẍ_rel|/(N/m), whichever actuator
    produces the acceleration.
  - The allocation-dependent part comes only from plate rotation (Ω̇×ρ, Ω×(Ω×ρ), 2Ω×ρ̇, spin terms),
    which only tilting produces.
- **Controller F (`bbp_int/friction_aware.py`):** the joint LQR+SR command passes a predictive filter.
  - Over the next 20 ms, it predicts max μ_req and min N/m. It uses:
    - the frozen contact recovery and full rolling model;
    - the estimated ball state (spin assumed 0);
    - the candidate carriage acceleration;
    - an internal bounded-acceleration servo model (second order, ω_n = 50 rad/s, ζ = 1),
      propagated from the applied commands.
  - If the budget would be exceeded, it applies the largest admissible fraction of the command change:
    - **tilt change first**, inside the shaper's feasible set;
    - **then the carriage change**;
    - otherwise the least-demanding candidate.
  - The weights are those of the original joint LQR. **No weight is retuned.**
- **Compared:** R (tilt-only), A (original joint LQR, the unconstrained reference), F
  (friction-aware), all with the E2c start-up.
- **Secondary measures, declared now:**
  1. Retention of the envelope advantage: (env_F − env_R)/(env_A − env_R).
  2. Retention of the settling-time advantage at matched captured speeds.
  3. Max μ_req and min N/m over captured runs against the design budget (0.15, 2 m/s²).
  4. μ_req at matched speeds.
  5. Filter activity (fraction of steps on which it intervened).
- **Expectation stated in advance, not a change of rule:** friction demand scales with the ball's
  relative deceleration. Capturing faster balls within the same tray distance therefore needs more
  friction for *any* controller. The primary μ criterion (max over captured runs, ≤ +10 % vs
  tilt-only) may be structurally hard to meet together with a ≥ 20 % larger envelope. If so, it will
  be reported as not met.

E1 (coordinated transport) follows after E2b.
