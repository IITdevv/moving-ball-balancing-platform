# Test plan and acceptance thresholds

The trial IDs follow guide §9. The **nominal truth plant** is the full rotating-plate rolling model
(model_derivation §6.2) with servo lag, rate limit and tilt saturation. The controller runs at Ts = 20 ms with ZOH, and the
integrator is RK4 with a 1 ms step.

**Failure** is any of the following: |x| or |y| ≥ rim (87.5 mm), normal force ≤ 0, or
a failed run is never counted as a success.

**Reduced-model validity** is reported as `a1_dev_max_mm`: the maximum ball-position difference
between the quasi-static model and the full model under identical inputs. `a1_ok` means a deviation
of 1 mm or less.

**Settling time** is the last time the radial error exceeds max(2 mm, 2 % of the initial error).
With camera noise, isolated noise-driven excursions can set it late in the run (for example the
shared ≈5.16 s values in G5). Read it together with the terminal error and RMSE. **Overshoot** is
NaN when the initial error is zero, as in the moving-base cases, in both languages.

| ID | Test | Acceptance |
|---|---|---|
| G1-* | Model unit tests (both languages) | All pass. The linearization matches finite differences to 1e-7. MATLAB and Python matrices agree to 1e-12 |
| S0 | Level plate with a centred ball stays at rest. A tilted plate rolls the ball downhill, matching the closed form x = ½γg·sin(α)·t² | Error vs the closed form < 1e-9 m (ODE) |
| S0b | A carriage acceleration step moves the ball in −x, matching the closed form | Error < 1e-9 m |
| S0c | Rim event is detected | Detected time matches the analytic crossing time to within 1 ms |
| S1 | Regulation from offsets (±40, ±30) mm and (60, 0) mm: PID vs LQR vs LQI | Stable, no rim hit. Settling time, overshoot, RMSE and effort are reported |
| S2 | Step and circle tracking (r = 40 mm, period 4 s) | Same reference for every controller. RMSE is reported |
| S3 | Carriage profiles: trapezoidal and S-curve | Xc and Vc continuous. ac continuous for the S-curve. Integration consistency < 1e-9 |
| S4 | Feedback-only vs feedback + FF on S3 profiles | Peak relative displacement and RMSE are reported |
| S5 | Kalman estimation with 1 mm noise and 20 mm initial error | Estimate converges. Velocity RMSE is reported |
| S6 | Robustness grid: γ, servo τ, ac error, latency, noise, tilt limit | Every run is reported. Failures are listed, not dropped |
| XC | MATLAB vs Python closed-loop trajectories on shared noise | max \|Δx\| < 1e-9 m on all compared cases |
