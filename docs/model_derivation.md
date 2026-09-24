# Model derivation (G0/G1)

Status: **derived analytically, then checked numerically** in MATLAB and Python.

Two plant models are used:

1. **Reduced quasi-static model** (§3). Guide option (ii). It is the basis for linearization and
   controller design.
2. **Full rotating-plate rolling model** (§6.2). Guide option (i). It keeps every rigid-body term
   under no-slip. It is verified against an independent inertial-frame rigid-body simulation and is
   the **truth plant** for all simulation trials from G2 onwards (decision D12).

Every trial reports the **A1 deviation**: the maximum ball-position difference between the two
models under identical inputs.

## 1. Frames and symbols

| Symbol | Meaning | Units |
|---|---|---|
| W = (X, Y, Z) | World frame. X points along the carriage rail, Z points up, Y = Z × X | – |
| Xc, Vc, ac | Carriage position, velocity and acceleration along X | m, m/s, m/s² |
| C | Carriage frame. It translates with the carriage and never rotates | – |
| T = (x_T, y_T, n) | Tray frame fixed to the plate. It is aligned with C when the plate is level (x_T ∥ X) | – |
| q = [x, y, vx, vy]ᵀ | Ball-centre position and velocity **relative to the tray**, along x_T and y_T | m, m/s |
| α, β | **Actual** effective plate tilts | rad |
| α_cmd, β_cmd | Commanded tilts. They differ from α, β only in the actuator variant | rad |
| m, r, I_b = c·m·r² | Ball mass, radius and central inertia (c = 2/5 for a solid sphere) | kg, m, kg m² |
| γ = 1/(1 + c) | Rolling-inertia factor, 5/7 for a solid sphere | – |
| k = γ g | Input gain of the linear model | m/s² per rad |

The carriage position is always written **Xc**. Lower-case x always means the ball's position relative
to the tray.

## 2. Tilt kinematics (gimbal, outer axis first)

The mechanism is a two-axis gimbal:

- The **outer** axis is fixed to the carriage and parallel to world **Y**. Rotation about +Y is α.
- The **inner** axis is carried by the outer frame and parallel to **x_T**. Rotation about −x_T is β.

The plate orientation is therefore

    R(α, β) = R_Y(α) · R_x(−β)

    x_T = R e1 = ( cos α,           0,       −sin α        )
    y_T = R e2 = ( −sin α sin β,    cos β,   −cos α sin β  )
    n   = R e3 = ( sin α cos β,     sin β,    cos α cos β  )

Sign convention check: +α lowers the +x edge, so gravity pulls the ball towards +x. +β lowers the
+y edge, so gravity pulls the ball towards +y. This matches the guide's §6 requirement that positive
tilt gives positive acceleration.

## 3. Rolling without slip on a frozen-orientation, translating plate

Assume the plate orientation is **held fixed** (Ω = 0) and the plate only translates, with acceleration
ac·X. In the non-rotating carriage frame the ball then feels a specific force per unit mass of

    f = g_vec − ac·X = (−ac, 0, −g)

Let F be the tangential contact friction force and p the ball's position in the plate plane. The
equations are:

- Translation: m p̈ = m f + N n + F
- Rotation about the ball centre: I_b ω̇ = (−r n) × F
- No-slip constraint: ṗ = r ω × n, so p̈ = r ω̇ × n

Eliminating F and ω̇ in the tangent plane gives (m + I_b/r²) p̈ = m f_t, so

    p̈ = γ · f_t,        γ = 1 / (1 + I_b/(m r²))

Projecting onto x_T and y_T gives the **quasi-static nonlinear model** used as the truth plant:

    ẍ = γ [ g sin α − ac cos α ]
    ÿ = γ [ g cos α sin β + ac sin α sin β ]

The guide's §6.1 model is recovered by setting cos α → 1 and dropping the ac·sin α term in ÿ. The
model here keeps the exact gravity and carriage projections for the gimbal order above.

**Contact condition.** Normal-direction balance gives N/m = −f·n:

    N/m = cos β ( g cos α + ac sin α )

A run is invalid if N ≤ 0. With |α| ≤ 15° and |ac| ≤ 2 m/s², N/m ≥ 8.6 m/s², so contact is
never at risk inside the actuator limits. The simulation still checks it.

**Rim and plate limit.** The rim is reached when |x| ≥ L − r or |y| ≥ L − r, where L is the plate
half-width. At that point the run is flagged as a **failure** and is not counted as a success.

## 4. Assumptions (every one of them is an approximation)

| ID | Assumption | Why it is acceptable here |
|---|---|---|
| A1 | The plate's angular velocity and acceleration are neglected in the ball dynamics (quasi-static orientation) | This is checked continuously by `eps_rot` (§6) |
| A2 | Pure rolling with no slip, rolling resistance or spin friction | The steel-ball-on-plate case is well approximated at small tilts. This is still a candidate for identification |
| A3 | The pivot lies in the ball-contact plane. The ball-centre offset r and the plate thickness above the pivot are ignored | Its effect enters only through the A1 terms |
| A4 | The carriage does not rotate. Rail pitch and yaw are ignored | Rigid rail assumed |
| A5 | The ball does not bounce off the rim | The rim is treated as a failure event, not modelled as dynamics |

## 5. Linearization at the centred, level equilibrium

The equilibrium is q = 0, α = β = 0, ac = 0. Using sin θ ≈ θ and cos θ ≈ 1, and dropping the
products (ac·α·β, α·β):

    ẍ = k α − γ ac,        ÿ = k β

    q̇ = A q + B u + E d,     y = C q + D u,     u = [α, β]ᵀ,  d = ac

    A = [0 0 1 0; 0 0 0 1; 0 0 0 0; 0 0 0 0]
    B = [0 0; 0 0; k 0; 0 k]
    E = [0; 0; −γ; 0]
    C = [1 0 0 0; 0 1 0 0]
    D = 0 (2×2)

**Analysis** (reproduced numerically by `analyze_linear_model`):

- **Controllability:** rank [B AB A²B A³B] = 4. Each axis is a double integrator driven by its own
  tilt, so every state can be steered.
- **Observability:** rank [C; CA; CA²; CA³] = 4. Position is measured and velocity is its derivative,
  so the full state is observable from the camera. The system is therefore stabilisable and
  detectable, so LQR and Kalman designs exist.
- **Eigenvalues:** all four are 0. A has two 2×2 Jordan blocks (geometric multiplicity 2 <
  algebraic multiplicity 4). This means the open loop is **not Lyapunov stable**, not merely
  "marginal": any nonzero initial velocity makes the position grow linearly (x(t) = x0 + v0 t), and a
  constant ac makes it grow quadratically.
- **Carriage disturbance:** it enters only the vx channel, through E. Matched feedforward with
  α_ff = ac/g (linear) or tan α_ff = ac/g (exact quasi-static equilibrium) cancels it, because E lies
  in the range of B.

**Discrete-time model** (ZOH at the sample time Ts):

    Ad = [I Ts·I; 0 I],   Bd = k [Ts²/2 · I; Ts · I],   Ed = −γ [Ts²/2; 0; Ts; 0]

## 6. Plate rotation: indicator and full model

### 6.1 Frame-acceleration indicator eps_rot (reported, not a pass/fail criterion)

In tray-frame components, with ρ = (x, y, r) and v = (vx, vy, 0):

    Ω  = (−β̇, α̇ cos β, α̇ sin β)
    Ω̇  = (−β̈, α̈ cos β − α̇β̇ sin β, α̈ sin β + α̇β̇ cos β)
    eps_rot = | (−Ω̇×ρ − Ω×(Ω×ρ) − 2Ω×v)_tangential |

For the gimbal, |Ω|² = α̇² + β̇², because Y ⊥ x_T. In the logs, Ω̇ is a central difference of the
servo rate over one control period Ts. eps_rot rises sharply with high-frequency tilt chatter,
which barely moves the ball. That is why it is an indicator only. §6.2 gives the actual measure.

### 6.2 Full rolling model on a rotating, translating plate

The plate frame T rotates with Ω, and its origin (the pivot) translates with the carriage
acceleration ac·X. The ball centre sits at ρ = (x, y, r) in T. The ball's absolute angular
velocity is ω = Ω + ω_r, and c = I_b/(m r²).

1. **No slip.** The contact material point moves with the plate point beneath it. The pivot terms
   cancel, leaving ρ̇ = r ω_r × n. This fixes the tangential part of ω_r = (n × ρ̇)/r + ω_n n. The
   component ω_n (drilling spin relative to the plate) is an extra state.
2. **Translation (inertial).** m[A_O + Ω̇×ρ + Ω×(Ω×ρ) + 2Ω×ρ̇ + ρ̈] = F + N n + m g.
3. **Rotation.** I_b(Ω̇ + ω̇_r|_T + Ω×ω_r) = −r n × F, and ρ̈ = r ω̇_r|_T × n.
4. **Eliminate F.** Use (n×F)×n = F_t and let f = g − A_O. Then

       ρ̈ = γ { [ f − Ω̇×ρ − Ω×(Ω×ρ) − 2Ω×ρ̇ ]_t − c r [ Ω̇×n + (Ω×ω_r)×n ]_t }
       ω̇_n = −Ω̇·n − (Ω×ω_r)·n

**Limiting cases** (all are unit tests):

| Case | Result |
|---|---|
| Ω = 0 | Reproduces §3 exactly |
| Constant α̇ = w | ẍ = γ(g sin α + w² x), the classical ball-and-beam Lagrangian |
| Plate spin-up under a ball at rest | ρ̈ = −r Ω̇×n. The ball centre stays inertially at rest, so the factor is 1, not γ |

**Independent verification** (`test_full_model_matches_independent_inertial_rigid_body_simulation`):
- The ball is treated as a free rigid body in the inertial frame, and the 3-component contact force
  is solved at each RK4 stage from the acceleration-level no-slip constraint (a 9×9 linear system).
- The plate follows prescribed aggressive two-axis tilting (0.15 rad at 7 rad/s, 0.12 rad at 5 rad/s)
  on a sinusoidally accelerating carriage.
- The plate-frame model agrees to within 1e-8 m after 1.5 s.
- In the same case the quasi-static model deviates by more than 1 mm, so the test discriminates.

**Servo rate jumps.** The first-order servo changes its rate instantly at each command update, so
Ω jumps by ΔΩ. Integrating the terms that are linear in Ω̇ across the jump gives the impulses
Δρ̇ = −γ[ΔΩ×ρ + c r ΔΩ×n]_t and Δω_n = −ΔΩ·n. The engine applies these (`full_impulse`).

**Remaining assumptions for the full model:** A2 (no slip, no rolling or spin resistance), A4
(rigid rail) and A5 (rim = failure). A1 and A3 are removed, because rotation terms and the
ball-centre height r are kept. The pivot is still assumed to lie in the contact plane. A plate
thickness above the pivot would add a constant normal offset to ρ, and is a candidate parameter
to measure.

### 6.3 Contact reaction and rolling feasibility (Stage 2)

The contact force per unit mass follows from the inertial translation equation once ρ̈ is known:

    F_c/m = ρ̈ + Ω̇×ρ + Ω×(Ω×ρ) + 2Ω×ρ̇ − f        (tray-frame components, ρ̈·n = 0)
    N/m   = (F_c/m)·n,     F_t/m = (F_c/m)_t,     μ_req = |F_t| / N   (N > 0)

- **Quasi-static limit (Ω = 0):** N/m = −f·n and |F_t|/m = (1−γ)|f_t|. Hence
  μ_req = (1−γ)·tan(tilt) = 0.0766 at 15° with no carriage acceleration.
- **Independent check:** `python/tests/test_stage2_physics.py` compares this with the contact force
  that the inertial-frame rigid-body simulation solves directly. They agree to 1e-6·g on three random
  two-axis motions. That simulation takes the plate angular velocity from finite differences of R(t),
  not from `_omega`, and `_omega` itself matches vee(Ṙ Rᵀ) to 1e-10.
- **Engine flags (both languages):** checked every 1 ms. N/m ≤ 0 → failure `contact`. μ_req > μ_s →
  failure `slip`. μ_s = 0.2 is **provisional** (`config/parameters.json` → `contact`) and must be
  measured for the real ball/tray pair.
- **Limit of the flags:** they apply to the smooth motion between command updates. The first-order
  servo's instantaneous rate jumps are impulses, which no finite friction or contact force can follow.
  Their size is logged as `impulse_sep_mm_s`: the largest jump of the plate surface away from the
  ball. It is a diagnostic of the idealization, not physics.

### 6.4 Second-order servo (sensitivity variant `full2`)

    θ̈ = ωn²(sat(θ_cmd) − θ) − 2ζωn θ̇,   ζ = 1,   ωn = 2/τ = 50 rad/s

- Also enforces the rate limit.
- The rate is continuous and the angular acceleration is bounded, so there are no impulses.
- It has 9 states: [x, y, vx, vy, α, β, ω_n, α̇, β̇].
- It is used only to test whether the contact findings are artefacts of the first-order idealization.
  All controllers are still designed on the first-order or ideal models.

## 7. Actuator variants (kept separate)

| Variant | Plant | States | Input |
|---|---|---|---|
| `full` | **Truth plant.** §6.2 model plus the first-order servo below | 7: [x, y, vx, vy, α, β, ω_n] | [α_cmd, β_cmd] |
| `full2` | Sensitivity only: §6.2 model plus the second-order servo (§6.4) | 9 | [α_cmd, β_cmd] |
| `ideal` | §3 model with α, β as inputs | 4 | [α, β] |
| `servo` | §3 model plus τ θ̇ = θ_cmd − θ, with a rate limit and saturation of θ_cmd to the tilt limit | 6: [x, y, vx, vy, α, β] | [α_cmd, β_cmd] |

Linear servo model:

    A6 = [A B; 0 −I/τ],   B6 = [0; I/τ],   E6 = [E; 0]

Every controller records which model it was designed on.
