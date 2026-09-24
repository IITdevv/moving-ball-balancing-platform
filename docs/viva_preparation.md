# Viva and question preparation

Each answer has three parts. **Answer** is what to say. **Reasoning** is why it is true, so you can
rebuild the answer rather than recite it. **Source** is where to check the number. All numbers are
simulation results with nominal (assumed) parameters.

---

## 1. State variables

**Q: Why these states?**
**Answer:** q = [x, y, vₓ, v_y]: the ball's position and velocity *relative to the tray*. The tilt
angles are the inputs, and the carriage position X_c is kept outside the state.
**Reasoning:** The camera measures the ball relative to the tray, and the rim limit is relative to the
tray, so the relative states are both what we measure and what we must keep small. X_c is planned
motion; it enters only through its acceleration a_c, which is measured. In LQRs-kf the two tilt
angles become states as well (6 states), because the servo makes them lag the command.
**Source:** report §II-A, §III.

**Q: Why not include the ball's spin?**
**Answer:** Under rolling without slip, the spin is tied to the velocity, so it adds no independent
state in the reduced model. The full model keeps one extra state, the drilling spin ω_n about the
normal, because plate rotation can change it.

## 2. The rolling factor γ = 5/7

**Q: Where does 5/7 come from?**
**Answer:** γ = 1/(1 + I/(m r²)). A solid sphere has I = (2/5) m r², so γ = 1/(1 + 2/5) = 5/7.
**Reasoning:** On an incline, gravity drives the ball (m g sin θ) and friction F opposes it. Friction
also spins the ball up: I·(a/r) = F·r, so F = I a/r². Then m a = m g sin θ − I a/r² gives
a = g sin θ/(1 + I/(m r²)). Part of gravity's work goes into rotation, so the ball accelerates at
5/7 of a frictionless block.
**If pushed:** a hollow ball (I = 2/3 m r²) gives γ = 0.6. That is one of the uncertainty-grid cases.

**Q: What friction does rolling need?**
**Answer:** From F = I a/r² with a = γ g sin θ: F = (2/7) m g sin θ, and N = m g cos θ, so
μ_req = (2/7) tan θ = 0.077 at 15°.
**Source:** report §II-D.

## 3. Linear state-space model

**Q: Derive A, B, E.**
**Answer:** Linearize ẍ = γ(g sin α − a_c cos α) at α = 0, a_c = 0: sin α ≈ α, cos α ≈ 1, so
ẍ = γ g α − γ a_c, and similarly ÿ = γ g β. With k = γ g = 7.007 m/s²/rad:
A = [0 I; 0 0], B = [0; k I], E = [0; 0; −γ; 0], C = [I 0], D = 0.
**Reasoning:** Each axis is a double integrator driven by the tilt. The coupling terms
(sin α sin β, a_c sin α) are second order and vanish in the linearization.
**Check:** the linearization matches finite differences of the nonlinear model to 1e-7 in both languages.

**Q: How is it discretized?**
**Answer:** Exactly, with a zero-order hold at T_s = 20 ms. Because A² = 0, e^{A T_s} = I + A T_s, and
the input matrix is [T_s²/2 · k I; T_s · k I].

## 4. Controllability and observability

**Q: Is the system controllable and observable?**
**Answer:** Yes, both matrices have rank 4.
**Reasoning:** B puts k·I into the velocity rows, and AB = [k I; 0] puts it into the position rows,
so [B AB] spans all four directions. C = [I 0] sees position and CA = [0 I] sees velocity, so position
measurements alone determine the full state. Observability is what makes a velocity estimator possible.

## 5. Open-loop stability and Jordan blocks

**Q: Why is the open loop unstable if all eigenvalues are zero?**
**Answer:** Eigenvalues on the imaginary axis are only marginally stable if they are semisimple (their
Jordan blocks are 1×1). Here λ = 0 has algebraic multiplicity 4 but geometric multiplicity 2: two
2×2 Jordan blocks. So e^{At} = I + A t grows linearly. The system is not Lyapunov stable.
**Reasoning:** Physically, an initial velocity v₀ gives x = x₀ + v₀ t, which is unbounded. A constant
a_c gives x ∝ t². That is why the level plate loses the ball in 0.92 s.

**Q: What does E ∈ range(B) mean?**
**Answer:** The disturbance enters through the same channel as the control, so the tilt can cancel it
exactly: γ g α_ff = γ a_c, i.e. tan α_ff = a_c/g (the nonlinear version). This is a *matched*
disturbance, which is what makes feedforward work.

## 6. PID vs LQR vs LQI

**Q: How was PID designed?**
**Answer:** Per axis, pole placement on k/s². The closed-loop characteristic polynomial is
s³ + k K_d s² + k K_p s + k K_i. Matching it to (s + 3)(s² + 4.8 s + 9) = s³ + 7.8 s² + 23.4 s + 27
gives K_d = 1.113, K_p = 3.339, K_i = 3.853.
**Why it overshoots (24 %):** the PID adds a zero, which causes overshoot even with well-damped poles.

**Q: Why is LQR better here?**
**Answer:** It uses full state feedback with a gain that optimally trades error against tilt effort,
and adds no zero, so it settles in about 1 s with no overshoot. The LQR poles are faster than the PID
design, so this compares the two designs as stated, not at equal bandwidth.

**Q: Why not LQI everywhere?**
**Answer:** Integrators remove the offset from an *unmeasured* constant disturbance, but they add
overshoot and reduce phase margin (25.9° for LQI-kf). Here the main disturbance, a_c, is measured, so
feedforward removes it without an integrator. From 58–60 mm offsets LQI's first command step even
demands more friction than assumed and slips at t = 0⁺.
**Source:** Table II, Table V.

## 7. LQR weights

**Q: How were Q and R chosen?**
**Answer:** Bryson's rule: each state or input is divided by its largest acceptable value, so
Q = diag(1/x_max², 1/x_max², 1/v_max², 1/v_max²) and R = I/u_max², with x_max = 30 mm,
v_max = 0.15 m/s and u_max = 0.1 rad. This gives K = [3.069 I  1.119 I], closed-loop poles equivalent
to s = −4.1 ± 2.5j.
**Reasoning:** Bryson's rule makes the weights mean something physical ("30 mm of error costs as much
as 0.1 rad of tilt"). Increasing x_max or decreasing u_max gives a gentler controller.
**Check:** matches MATLAB `dlqr`.

## 8. Kalman filter assumptions

**Q: What does the Kalman filter assume?**
**Answer:**
- A linear model with the command and the measured a_c as known inputs.
- White Gaussian measurement noise with σ = 1 mm.
- Process noise: an acceleration that is constant over each sample, σ_a = 0.3 m/s². It represents
  everything the linear model gets wrong.
- Time-invariant, so the steady-state gain is used.
**Reasoning:** σ_a is a tuning knob. Larger σ_a trusts the camera more (faster, noisier), smaller
trusts the model more. The empirical error covariance over 6×10⁴ steps matched the predicted
(I − MC)P within 5 %, so the filter is consistent with its assumptions.

**Q: Why is it so much better than differencing?**
**Answer:** A backward difference of positions with 1 mm noise at 20 ms has noise √2·σ/T_s ≈ 71 mm/s;
filtering brings it to 27–29 mm/s. The Kalman filter uses the model and the known inputs, giving
8–10 mm/s, and it can predict through dropped frames.

**Q: Separation principle?**
**Answer:** For the linear model, the closed-loop eigenvalues are those of the LQR and those of the
estimator, so each can be designed separately. It does not guarantee robustness; the loop margins are
checked separately (§MIMO robustness).

## 9. Sampling and numerical integration

**Q: Why 50 Hz and RK4 at 1 ms?**
**Answer:** 50 Hz is the camera rate. The closed-loop poles are around 5 rad/s, far below the 157 rad/s
Nyquist frequency. The plant is integrated at 1 ms with fixed-step RK4, and commands are held for 20 ms
(sampled-data simulation).
**Reasoning:** A fixed step makes both languages run the same arithmetic, which is why they can agree
to 1e-14 m. The step size was checked against an adaptive DOP853/ode89 solution (agreement 1e-8) and
closed forms (1e-12).

## 10. Feedforward and preview timing

**Q: Why preview by τ + T_s/2?**
**Answer:** A first-order servo following a ramp lags by τ = 40 ms. A zero-order hold adds on average
half a sample, 10 ms. Commanding the feedforward for a_c(t + 50 ms) makes the actual tilt line up with
the actual acceleration.
**Reasoning:** Feedforward alone gives 14.4 mm because the tilt arrives late; preview gives 5.3 mm.
**Is it cheating?** No, because the carriage trajectory is planned in advance. It would not apply to an
unknown disturbance.

## 11. Contact forces

**Q: What is N physically?**
**Answer:** The normal reaction of the tray on the ball. It is recovered from the full model:
F_c/m = ρ̈ + Ω̇×ρ + Ω×(Ω×ρ) + 2Ω×ρ̇ − f, then N is its normal component and F_t the tangential part.
**Meaning:** If N ≤ 0, the tray would have to pull the ball, so the ball lifts off (contact lost). If
the tray drops away faster than gravity can follow, N goes negative.

**Q: Why can a positive N still fail?**
**Answer:** Rolling also needs |F_t| ≤ μ_s N. A small N with a large F_t means the ball slips even though
it stays in contact. That is what happens to LQI from 58–60 mm: N/m ≈ 0.5 m/s² (still positive), but
μ_req = 1.4–1.8.

## 12. Friction feasibility

**Q: How close are we to slipping?**
**Answer:** Over all valid runs, μ_req reaches 0.185 against the assumed μ_s = 0.2. The margin is
small, so μ_s must be measured before any conclusion about slip is trusted.
**Q: What does command shaping do?**
**Answer:** It limits the tilt rate (3 rad/s) and acceleration (50 rad/s²). Plate acceleration is what
unloads the contact and demands friction, so bounding it restores validity: PID becomes valid in 7/8
noisy scenarios, LQR-diff in 8/8, at 3–9 % more RMSE.

## 13. Servo modeling

**Q: What is wrong with the first-order servo?**
**Answer:** Its tilt rate jumps instantly at each command update, which would need infinite angular
acceleration. In the full model this becomes a velocity impulse: the ball stays inertially at rest
while the plate moves under it, and the plate surface can jump away from the ball at up to 118 mm/s.
The impulsive contact force cannot be checked against μ_s.
**What we did:** reran all G4–G6 trials with a critically damped second-order servo (ω_n = 50 rad/s,
bounded acceleration). Failures rose from 4 to 17 of 71, but LQR-kf with or without preview stayed
valid. Labels in `results/stage3/validity.csv` record which results hold under both.

**Q: Why does a *faster* servo fail?**
**Answer:** A first-order servo stepping by Δθ decelerates at Δθ/τ²; halving τ quadruples it. From a
50 mm offset the first command is large, so the plate accelerates away from the ball at t = 0⁺. With
τ = 20 ms three controllers lose contact and LQI slips. The grid used only the first-order servo, so
this reflects its idealized step response.

## 14. Robustness margins

**Q: Why break the loop at the plant input?**
**Answer:** Uncertainty is mainly in the actuator (servo). Input margins say how much actuator gain,
phase or delay error the loop tolerates. Because the two axes are decoupled, the per-axis margins are
exact MIMO margins.

**Q: What do the numbers mean?**
**Answer:** M_s is the peak of the sensitivity; M_s < 2 is a common target (only LQRs-kf, 1.71, meets
it). Phase margin: designs on the ideal model keep 26–34°, because the 40 ms servo adds phase lag near
crossover. The delay margin is PM divided by the crossover frequency: 133 ms for LQRs-kf. PID and LQI
are conditionally stable (they have a lower gain margin too).

**Q: Why not a disk margin?**
**Answer:** It would give a combined gain-and-phase margin. For decoupled axes the classical margins
plus M_s already bound it roughly; a disk-margin analysis is listed as future work.

## 15. Limitations

- All parameters are nominal assumptions; μ_s = 0.2 is not measured.
- The servo model is idealized. It is the dominant uncertainty.
- Rolling resistance, slip dynamics, backlash, camera distortion and belt compliance are not modelled;
  a pure-rolling violation ends a run instead of being simulated.
- One weighting per design, not tuned to equal bandwidth.
- MATLAB–Python agreement is verification (the code implements the model), not validation (the model
  matches reality).
- The Simulink model covers one stationary, noise-free case with the reduced model plus servo.

## 16. Future experimental validation

**Q: What would you test first on hardware?**
**Answer:** In this order: identify the servo (step and chirp: τ or ω_n, rate and acceleration
limits), measure μ_s (slip-onset incline test: μ_s ≈ (2/7) tan θ_slip), measure camera noise and
latency, then balance on a stationary tray (compare with S1a), and only then move the carriage
(compare with S4).
**Reasoning:** The simulation says the servo and friction are the two things most likely to change the
conclusions, so they come first. Each measured value goes back into `config/parameters.json` and the
affected studies are rerun.
