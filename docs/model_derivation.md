# Model derivation (G0/G1)

Status: **derived analytically, then checked numerically** by the G1 tests in MATLAB and Python.
Model class: **reduced-order, quasi-static-orientation model**. This is option (ii) in the project
guide §6.1. It is **not** a complete nonlinear rotating-frame model. Its validity is checked during
every simulation with the indicator `eps_rot` in §6.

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

## 6. Validity indicator for the quasi-static approximation (A1)

When the plate rotates, its angular velocity is **exactly** Ω = α̇ Y − β̇ x_T. Because Y ⊥ x_T:

    |Ω|² = α̇² + β̇²
    |Ω̇|² = α̈² + β̈² + (α̇ β̇)²

The quasi-static model neglects the frame accelerations of the rotating tray: the Euler, centrifugal
and Coriolis terms. In tray-frame components, with ρ = (x, y, r) the ball-centre offset from the
pivot and v = (vx, vy, 0):

    Ω  = (−β̇, α̇ cos β, α̇ sin β)
    Ω̇  = (−β̈, α̈ cos β − α̇β̇ sin β, α̈ sin β + α̇β̇ cos β)
    e  = −Ω̇ × ρ − Ω × (Ω × ρ) − 2 Ω × v
    eps_rot = |(e_x, e_y)|        [m/s²]   (only the in-plane part accelerates the ball)

These terms are evaluated **exactly** from the logged states; they are not simulated. eps_rot omits
the rolling factor γ < 1, so it overstates their effect on the ball by 1/γ = 1.4. For this gimbal
the Coriolis term from α̇ acting on vx points along the plate normal, so it changes only the
contact force. The part that matters for control is mostly Ω̇·r, a tangential kick from tilt
acceleration acting at the ball-centre height, plus the centrifugal term Ω²·x.

The simulations report the peak and the RMS of eps_rot over each run. A run is inside the model's
validity when **RMS(eps_rot) ≤ 0.10 × authority**, where authority = γ·g·sin(tilt_limit) =
1.81 m/s² is the largest acceleration the tilt can produce. The peak is always reported alongside.

Peaks occur at command steps. There, the first-order servo idealization makes the tilt rate jump
instantly, so Ω̇ is taken as a central difference of the servo rate over one control period Ts rather
than a pointwise derivative.
The no-slip coupling of the ball's spin to the plate's rotation is a further neglected effect of
the same order.

eps_rot is a **consistency indicator** for the frame-acceleration terms, not a solution of the full rotating-plate model. A scenario that fails the RMS criterion must be reported as outside the model's validity.

## 7. Actuator variants (kept separate)

| Variant | Plant | States | Input |
|---|---|---|---|
| `ideal` | §3 model with α, β as inputs | 4 | [α, β] |
| `servo` | §3 model plus τ θ̇ = θ_cmd − θ, with a rate limit and saturation of θ_cmd to the tilt limit | 6: [x, y, vx, vy, α, β] | [α_cmd, β_cmd] |

Linear servo model:

    A6 = [A B; 0 −I/τ],   B6 = [0; I/τ],   E6 = [E; 0]

Every controller records which model it was designed on.
