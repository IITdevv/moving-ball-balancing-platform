# Integrated carriage–tray control: feasibility study (proposal for approval)

**Status:** approved 2026-09-24 (branch `research/integrated-control`, from tag `sim-v1.0`). E2 is
first, and E1 is kept as the reference experiment. Analysis code: `research/feasibility_calc.py` →
`research/results/feasibility.json`. It reads the frozen baseline read-only.

**Scope:** the reversible extension "the carriage is an actuator, not a disturbance". Flight,
impact, fuzzy supervision and new mechanisms are deferred; §12 summarises what the analysis says about
them for the longer-term plan.

---

## 1. Augmented nonlinear model (reusing the verified plant)

The full rotating-plate plant `f_servo_full(z, cmd, a_c, p)` already takes the carriage acceleration
as an input. It is reused **unchanged**. The only new physics is a carriage subsystem that produces
the actual acceleration a_c fed into it.

| Group | States | Source |
|---|---|---|
| Ball (tray frame) | x, y, vₓ, v_y, ω_n | frozen full model |
| Tray actuators | α, β (first-order servo), or α, β, α̇, β̇ (second-order variant) | frozen |
| Carriage | X_c, V_c | new: Ẋ_c = V_c, V̇_c = a_c |
| Carriage actuator | level 0: none (a_c = a_c,cmd); level 1: a_c with first-order lag τ_c and limits; level 2 (after identification): motor, belt and drive model | new |
| Estimator | ball KF states (existing), carriage from encoder | existing plus encoder |

Four carriage-acceleration signals are kept distinct in code and logs:

| Signal | Meaning |
|---|---|
| a_c,cmd | What the controller asks for |
| a_c | What the carriage actually does (actuator output; enters the ball plant) |
| a_c,meas | What the controller sees (encoder differentiation or IMU; noise and delay) |
| d | External disturbance: a tracking error injected into a_c, or ball-side disturbances (§7) |

**Inputs:** u = [α_cmd, β_cmd, a_c,cmd].

**Constraints:**
- |α|, |β| ≤ 15° and the servo rate limit;
- |V_c| ≤ 0.5 m/s, |a_c| ≤ 2 m/s², |ȧ_c| ≤ 20 m/s³;
- |X_c| ≤ 0.22 m (soft travel limit);
- rim |x|, |y| ≤ 87.5 mm;
- N > 0 and μ_req ≤ μ_s.

## 2. Linearization, input structure, controllability and observability

### 2.1 Definitions

| Item | Definition |
|---|---|
| **Linearization point** | Level tray (α = β = 0), ball at rest at the centre, carriage at rest, a_c = 0; reduced (quasi-static) model |
| **State vector**, ideal carriage (8) | q = [x, vₓ, X_c, V_c, α, y, v_y, β]ᵀ |
| **State vector**, carriage loop (9) | q = [x, vₓ, X_c, V_c, α, a_c, y, v_y, β]ᵀ |
| **Input vector** | u = [α_cmd, β_cmd, a_c,cmd]ᵀ |
| **Tilt actuators** | First order, α̇ = (α_cmd − α)/τ, τ = 40 ms (the `sim-v1.0` servo; rate limit and saturation ignored in the linearization) |
| **Carriage actuator** | Level 0: a_c = a_c,cmd (ideal). Level 1: ȧ_c = (a_c,cmd − a_c)/τ_c, with τ_c = 50 ms as a **placeholder** until the drive is identified |
| **Camera assumption A (carriage-mounted, the `sim-v1.0` assumption)** | Measures the ball relative to the tray: y_cam = [x, y]ᵀ |
| **Camera assumption B (fixed in the room)** | Sees only the ball's world position: y_cam = [x + X_c, y]ᵀ (small-angle; tray markers not used) |
| **Carriage encoder** | y_enc = X_c |

Linear model:
- ẋ = vₓ, v̇ₓ = γ g α − γ a_c
- Ẋ_c = V_c, V̇_c = a_c
- ẏ = v_y, v̇_y = γ g β
- plus the actuator equations above.

### 2.2 Input structure

The ball-acceleration input matrix is [ẍ; ÿ] = B [α; β; a_c] with

B = [[7.007, 0, −0.714], [0, 7.007, 0]].

- **Rank 2.** There are three inputs but only two independent ball-acceleration directions.
- **Null direction** (dα, dβ, da_c) ∝ (1, 0, g), the nonlinear tan α = a_c/g. A tilt of a_c/g cancels a
  carriage acceleration exactly. This is the feedforward of `sim-v1.0`, seen from the other side.
- The structure holds away from level. At (α, β, a_c) = (15°, 15°, −2 m/s²) the rank is still 2 and
  the null direction is (0.108, 0.007, 1).
- **y is steered only by β.** a_c enters ÿ only through the second-order term sin α sin β
  (coefficient 0.048 at 15°/15°).

### 2.3 Rank results (PBH test, `feasibility.json` → `augmented`; identical conclusions for level 0 and level 1)

| Inputs used | Controllable? | Why |
|---|---|---|
| α, β, a_c | **Yes** (rank 8/8; 9/9 with the carriage loop) | |
| α, β only (the `sim-v1.0` architecture) | No | X_c, V_c cannot be influenced: the carriage is a plan, not a control |
| a_c only | No | y cannot be influenced |

These results hold **for the stated measurement models**. Observability depends on what is measured,
not on the camera as such.

| Measurement model | Observable? | Why |
|---|---|---|
| Camera A (tray-mounted), ball only: [x, y] | No | X_c, V_c never appear in the measurement |
| Camera A + carriage encoder: [x, y, X_c] | **Yes** | |
| Camera B (fixed), ball only: [x + X_c, y] | No | A ball drifting one way while the carriage drifts the other gives the same image |
| Camera B + carriage encoder | **Yes** | |
| Camera B that also tracks carriage or tray fiducials: [x + X_c, y, X_c] | **Yes** | Vision measures X_c; mathematically the same as the encoder case |

**Design choice:** X_c must be measured. Vision with fiducials could do it in principle, but a
dedicated carriage encoder is preferred:
- it is independent of lighting and occlusion;
- it has a much higher rate and lower latency than a 50 Hz camera, which matters for the carriage
  loop's bandwidth;
- it gives a direct V_c estimate;
- it keeps the camera's processing budget for the ball.

A PBH minimum rank
of n − 1 means "not controllable/observable". It is not a count of the missing modes.

## 3. Redundancy: allocation, not a new ball degree of freedom

Along x there are two inputs for one ball-acceleration direction. They differ in authority, bandwidth
and cost:

| Input | x-authority on the ball (at its limit) | Bandwidth | What it costs |
|---|---|---|---|
| Tilt α | γ g sin 15° = **1.81 m/s²** | servo, τ ≈ 40 ms (assumed) | Tilt range; friction demand |
| Carriage a_c | γ a_max = **1.43 m/s²** | belt drive (unknown) | **Carriage travel and velocity** |
| Both, same sign | 3.19 m/s² (transiently) | | |

The carriage's effect **integrates into its own state.** Over a manoeuvre from time 0 to T:

- Change of relative ball velocity from the carriage = −γ (V_c(T) − V_c(0)). This is **zero for a
  manoeuvre that starts and ends at rest.**
- Change of relative ball position = −γ (ΔX_c − V_c(0) T). The ball moves 5/7 of the carriage's net
  displacement relative to the tray, and 2/7 of it in the world.

**Transient braking authority vs net effect.**
- *During* a manoeuvre, the carriage adds up to γ a_max = 1.43 m/s² of relative ball acceleration,
  on top of the tilt's 1.81 m/s². Braking can therefore be much stronger for a while.
- The carriage's velocity limit caps what it can lend: while it speeds up from rest to v_max, it
  changes the ball's relative velocity by at most γ v_max = **0.36 m/s** (reached after 0.35 s with
  the jerk limit).
- When it brakes back to rest, it gives the same 0.36 m/s back in the opposite direction. The **net**
  change over a rest-to-rest manoeuvre is zero.
- What remains is *timing* and *position*. The carriage absorbs the ball's excess speed while the
  tilt, which has no such budget, removes it. The carriage then hands the ball back more slowly or
  after the tilt has recovered, and the ball ends up displaced by 5/7 of the carriage's net
  displacement.
- For regulation at rest, the carriage therefore cannot remove relative velocity permanently. It can
  only change *when* the tilt must act, and trade carriage travel for ball position. For transport, the null
direction lets the carriage move without disturbing the ball, which is what preview feedforward
already exploits.

**Consequence for transport time under the current limits:** tilt can cancel up to g tan 15° =
2.63 m/s², above the 2 m/s² carriage limit. The carriage limits (S-curve 0.4 m in 1.15 s), not the
tray, set the minimum transport time. Joint control **cannot shorten transport** unless the carriage
limits are raised. Its possible value lies elsewhere:
- **(i) Error rejection through the carriage:** feedback on the ball state, not only planned motion.
- **(ii) Extra x-authority when tilt saturates:** capture, large disturbances, a reduced tilt limit.
- **(iii) Trajectories the servo can follow:** shaping a_c for the real tilt dynamics, reducing the
  5.3 mm residual of preview FF.

## 4. Joint vs hierarchical architectures

| | Reference (sim-v1.0) | **A: joint state-space** | **B: hierarchical** |
|---|---|---|---|
| Tray | LQR-kf (+FFp) | Part of one controller | Frozen LQR-kf (+FFp), unchanged |
| Carriage | Fixed S-curve plan | Commanded from the full state (ball, tray, carriage) | Planner re-times or replans a_c from the estimated ball and tilt state |
| Formulation | — | LQR on the x-chain [x, vₓ, α, X_c − X_ref, V_c (, a_c)], inputs (α_cmd, a_c,cmd); y-chain unchanged. Weights on α and a_c set the allocation. Then constrained MPC (travel, v, a, jerk, tilt, rim, linearized friction) if saturation matters | Rules: e.g. scale a_c by the tilt headroom; brake if the predicted ball stopping distance exceeds the rim margin; replan the remaining S-curve |
| Strength | Uses the redundancy optimally; handles constraints (MPC) | Minimal change; the verified tray loop is kept; easy to reason about |
| Weakness | New tuning; MPC needs a QP solver (new dependency); fairness of comparison | Suboptimal allocation; planner rules can chatter |
| Needs | Carriage encoder; a_c estimate | Same |

**Recommendation:** build B first, because it keeps the verified loop. Then build A as LQR before
MPC. Add MPC only if constraint activity is shown to matter.

## 5. Proposed first integrated-control simulation (smallest viable experiment)

**Scope:** x-axis only (y regulated by the frozen LQR-kf); ideal acceleration carriage (level 0) with
the existing v/a/j/travel limits; full-model truth plant; both servo models; 1 mm camera noise;
T_s = 20 ms.

- **E1: transport.** Rest to rest, 0.4 m, ball starting at the centre.
  - Compare: (R) S-curve + LQR-kf+FFp (frozen); (B) the same, plus a ball-aware planner; (A) joint
    LQR with a carriage-position objective.
  - Metrics: transport time (carriage within 1 mm and ball within 2 mm of target, both held), final
    carriage error, peak and RMS ball displacement, tray effort, a_c and jerk used, μ_req max, N min,
    failures.
- **E2: capture and recovery on a stationary-base task.**
  - The ball enters at the rim moving inward (S5a-type initial velocity, swept 0.3–1.2 m/s).
  - Compare: tilt only (frozen LQR-kf, carriage at rest) against coordinated (A and B, carriage
    allowed to move within its travel and to return to rest).
  - Metric: the **capture envelope**, the largest entry speed captured without rim contact or slip,
    plus recovery time, carriage travel used and friction demand.
  - Analytical reference values (reduced model, no lag, not simulation results):
    - tilt only: 0.80 m/s;
    - **1.20 m/s is an unconstrained upper bound, not an achievable figure.** It lets the carriage
      follow the ball over its whole one-sided travel and ignores its velocity, acceleration and jerk
      limits and the need to stop.
  - Capture runs are **evaluated with the carriage constraints**:
    - |V_c| ≤ 0.5 m/s, |a_c| ≤ 2 m/s², |ȧ_c| ≤ 20 m/s³;
    - at every instant |X_c| + d_stop(V_c, a_c) ≤ 0.22 m, where d_stop is the jerk-limited stopping
      distance (87.5 mm from 0.5 m/s);
    - the carriage must end at rest inside the travel limit.
  - The travel used and the carriage's final position are reported with every capture.

**Decision rule (set before running):** the idea is **useful** if A or B improves one metric
(E1: peak displacement, or E2: capture envelope) by ≥ 20 % while not worsening:
- transport time, by > 5 %;
- μ_req max, by > 10 %;
- failures, at all;

under **both** servo models. Otherwise the result is recorded as negative evidence and the project
continues with `sim-v1.0`. A controller that "improves" balancing by not moving the carriage fails
E1 on transport time.

## 6. Additional code modules (on the research branch only)

| Module | Purpose |
|---|---|
| `python/bbp_int/carriage.py` | Carriage levels 0 and 1: limits, commanded vs actual vs measured a_c, tracking-error injection |
| `python/bbp_int/augmented.py` | Augmented model, linearization, allocation and null-space analysis (moved from `feasibility_calc.py`) |
| `python/bbp_int/simulate_joint.py` | Sampled-data engine with carriage states. Reuses `bbp.model.f_servo_full` / `f_servo2_full`, the impulses, contact checks, noise and logging conventions |
| `python/bbp_int/planner.py` | Existing trapezoid and S-curve (imported); quintic; replanning; braking profile |
| `python/bbp_int/controllers_joint.py` | A: joint LQR (then MPC); B: hierarchical planner around the frozen `LQR-kf` |
| `python/bbp_int/disturbances.py` | Initial displacement and velocity, lateral impulse (post-slip rolling state), carriage tracking error, braking event, sensor dropout and bias |
| `python/bbp_int/metrics_joint.py` | Transport and ball metrics (§5) |
| `python/scripts_int/`, `results_int/` | Entry points; outputs (large files ignored) |

`python/bbp` is imported and never edited. MATLAB mirroring is deferred: results stay
"Python-only, not cross-checked" until a mirror exists, and that label goes on every figure.

## 7. Tests and acceptance criteria

**Existing:**
- The original 124 Python and 40 MATLAB tests run **unchanged** in the new worktree and must pass
  first.
- New tests live in `python/tests_int/` with a separate pytest invocation, so the frozen count stays
  124.
- No tolerance is weakened.

| New test | Acceptance |
|---|---|
| **Engine equivalence** | With a_c,cmd = the planned S-curve and an ideal carriage, `simulate_joint` reproduces `bbp.simulate` for S4 (LQR-kf+FFp, both servos): positions equal to ≤ 1e-12 m and identical failure flags |
| Carriage dynamics | Level 0 integrates X_c, V_c exactly (closed form for constant jerk); level 1 step response matches e^(−t/τ_c); limits are never exceeded (v, a, jerk, travel) |
| Augmented linearization | Matches finite differences of the nonlinear augmented model to 1e-7; the PBH results of §2 are reproduced |
| Control allocation | Commanding along the null direction (α = atan(a_c/g)) gives zero reduced-model ball acceleration to 1e-12; the full model shows only the rotation terms |
| Carriage tracking | Joint controller reaches X_ref within 1 mm and holds it; no steady-state offset under a constant a_c bias with integral action |
| Constraints | Under saturation tests, commanded and actual signals never exceed the limits; travel limit respected with the ball off-centre |
| Coordinated operation | E1/E2 scenarios run to completion; logs contain all four a_c signals; determinism (same inputs → same output) |
| Contact and friction | N and μ_req checked every 1 ms including t = 0⁺ (same engine rule); a failure ends the run |
| Workspace guard | `bbp.__file__` resolves inside the research worktree, so tests cannot silently run `main`'s code |

## 8. Reversible Git and worktree plan

Confirmed (read-only):
- Tag `sim-v1.0` → `f7e7721` (annotated), unchanged.
- `main` is at `8947853`: `sim-v1.0` plus the prototype commit only.

```bash
git worktree add ../bbp-integrated -b research/integrated-control sim-v1.0
```

- The branch starts from the frozen tag, without the prototype commit. The prototype experimental
  model (pivot offset) can be cherry-picked later if needed.
- Separate virtual environment in the worktree (`uv venv; uv pip install -e .`). The main `.venv` has
  `bbp` installed from `main`'s path, and the workspace-guard test prevents mixing.
- All outputs go to `results_int/` inside the worktree. `results/` stays byte-identical.
- The branch is never merged into `main`, the tag is never moved, and nothing is force-pushed.
- **To abandon:** `git worktree remove ../bbp-integrated` keeps the branch as evidence. To continue
  later: `git worktree add ../bbp-integrated research/integrated-control`.
- Any later adoption into the course work would be a new tag (e.g. `sim-v2.0`), never a change to
  `sim-v1.0`.

## 9. Risks

| Risk | Mitigation |
|---|---|
| The idea gives no benefit (transport is carriage-limited; preview FF already uses the null direction) | Decision rule set in advance (§5); a negative result is kept |
| The new engine silently differs from the frozen one | Engine-equivalence test to 1e-12 m before any new result |
| Wrong `bbp` imported from `main`'s venv | Separate venv and the workspace-guard test |
| Conclusions depend on the unknown carriage dynamics (τ_c, belt compliance) | Level 0, then level 1 with a τ_c sweep; no level 2 before identification; report sensitivity |
| Carriage feedback consumes travel near the ends | Travel constraint in A (MPC) and B (planner); report the travel used |
| Coordinated motion increases friction demand (a_c is a horizontal specific force) | μ_req in metrics and in the MPC constraints; both servo models |
| Unfair comparison (more authority, preview or information for the new controller) | Matched limits, noise, T_s, destination and initial state; the same planned-profile knowledge for R, A and B |
| MPC solver dependency and timing | LQR first; MPC only if needed; solver added to the branch's environment only |
| Python-only results | Clearly labelled; MATLAB mirror before any publication claim |

## 10. Recommendation

Approve **E2 (capture envelope)** as the first experiment, with hierarchical control B and then joint
LQR A, with the ideal carriage and the engine-equivalence test as the entry gate. Then run E1.
- E2 is where the analysis predicts a real, measurable benefit: extra x-authority and carriage travel
  when tilt saturates.
- E1 is where the analysis predicts little benefit under the current limits. That is worth confirming,
  but it is unlikely to be the headline.
- Both need only the planned carriage, not new mechanisms. The stationary-tray build continues
  unaffected, and hardware starts with the fixed-trajectory architecture.

## 11. Motion profiles (for E1 and later)

The trapezoid (0.4 m in 1.05 s) and S-curve (1.15 s) are kept. Under the same v, a and j limits, a
quintic rest-to-rest move needs **1.5 s**: it is velocity-limited, because its peak speed is 1.875 D/T.
Sinusoidal/cycloidal, reciprocating, variable-jerk, braking and replanned profiles go in
`planner.py`, all under one limit set. Profile generation (open loop) stays separate from adaptive
planners (B).

## 12. Longer-term Phase 2 items (deferred; analysis only)

- **Tasks that fit the existing rolling model:**
  - regulation (A), coordinated transport (B), repositioning (E);
  - capture from a smooth ramp (C);
  - carriage braking, tilt disturbances, initial displacement and velocity (D).
- **Tasks needing new dynamics:**
  - a lateral impulse: a short slip phase (a struck ball slides, then rolls; a post-slip initial
    state is a first approximation);
  - a drop onto the tray (impact and bounce);
  - flight and catching (F, G): a hybrid system with rolling, sliding, flight and impact modes. Flight
    needs 3D ball position and velocity plus spin.
  - Guards: N ≤ 0 (rolling → flight); |F_t| > μ_s N (rolling → sliding); slip velocity → 0
    (sliding → rolling); gap = 0 and approaching (flight → impact). Impact resets: e (restitution)
    and a friction impulse.
- **Can the existing mechanism launch the ball?** Not in a controlled way.
  - The carriage is horizontal: at 15° tilt it changes N/m by at most a_c sin 15°, leaving
    ≥ 8.65 m/s². It cannot unload or launch.
  - A tilt "flick" gives a normal speed ω x: zero at the centre. At the rim it gives 0.26 m/s at
    3 rad/s (3.5 mm apex) or 0.70 m/s at 8 rad/s (25 mm apex, beyond the servo requirement). It
    needs > 112 rad/s² deceleration afterwards, and the launch is tilted, spinning and
    position-dependent.
  - Contact loss is not a launch. **Repeatable popping or juggling needs a vertical (heave) actuator
    or a dedicated launcher.** Examples: a 25 mm apex needs 0.70 m/s (8.3 mm stroke at 3 g); 50 mm
    needs 0.99 m/s (16.7 mm stroke).
- **Sensing for flight:** a 25 mm hop lasts 143 ms. That is 7 frames at 50 fps (too few to predict
  landing) and 34 at 240 fps. The ball's image size changes only 6 % at 0.4 m camera height, so the
  top camera cannot measure height. A side or stereo camera at ≥ 200 fps is needed, with synchronized
  timestamps, containment (enclosure or net), and an energy-absorbing catch surface or motion.
- **Disturbance generation:** ramp release, initial displacement, calibrated low-energy impulse
  (pendulum striker), safe braking, commanded tilt step, small drops. For each: the disturbed
  quantity, how it is measured, repeatability, rolling/slip/impact class, model change, safety. To be
  tabulated when those experiments are planned. Ramp release and initial displacement come first:
  they are rolling-only and fit E2.
- **Fuzzy supervision:** a supervisory layer (mode selection, a_c allowance, profile choice, reference
  shifting) above the conventional controllers and below an independent hard safety layer. It is to be
  compared with a deterministic rule-based supervisor using the same inputs, outputs and experiments.
  Not before A and B are established.
- **Research contribution (measurable):**
  - The capture envelope and recovery performance of a tray whose carriage is an actuator,
    compared with the same tray using carriage-as-disturbance, under matched constraints.
  - The transport-time versus ball-excursion trade-off of coordinated vs fixed-profile control,
    quantified in simulation and then on hardware.
  - Relevance: payload stabilisation and catching on moving bases. It is not a model of every
    industrial transport system.
