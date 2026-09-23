# Decision log

| # | Date | Decision | Rationale / status |
|---|---|---|---|
| D1 | 2026-09-23 | *(superseded in part by D12)* Model rigor: **quasi-static orientation model** (guide §6.1 option ii), with an `eps_rot` validity bound | Adequate for a course-level MIMO design. The rotating-frame terms are bounded rather than modelled. The full Lagrangian model is deferred |
| D2 | 2026-09-23 | Tilt mechanism: **two-axis gimbal**. The outer axis ∥ world Y gives α; the inner axis ∥ x_T gives β | Gives exact, simple kinematics R = R_Y(α)R_x(−β) |
| D3 | 2026-09-23 | Tray x_T ∥ carriage travel X | Puts ac mainly in the x channel |
| D4 | 2026-09-23 | Ball: **solid steel, Ø25 mm**, γ = 5/7 | A hollow ball (γ = 3/5) is kept as a robustness case |
| D5 | 2026-09-23 | Provisional numbers: plate 0.20 m, tilt ±15°, camera 50 Hz with 1 mm noise, servo τ = 40 ms at 8 rad/s, carriage travel 0.5 m, 0.5 m/s, 2 m/s², 20 m/s³ | All labelled **provisional** in `config/parameters.json` |
| D6 | 2026-09-23 | MATLAB is the source of truth and Python is the independent cross-check. The closed loop uses fixed-step RK4 (1 ms) with the controller at 50 Hz (ZOH) in both languages. Noise sequences are generated once and shared through CSV files | This gives a bit-for-bit comparable algorithm, so any cross-language differences reflect implementation errors only |
| D7 | 2026-09-23 | Python code lives in one package, `python/bbp/`, instead of separate `python/models`, `python/controllers` and so on | Simpler imports. The modules mirror the MATLAB folders |
| D8 | 2026-09-23 | Controllers are designed on the **ideal 4-state model** and evaluated on the **servo 6-state nonlinear plant** with saturation | This is stated in each result. An augmented-plant LQR is added only if robustness requires it |
| D9 | 2026-09-23 | Reference construction shared by **all** controllers: q_ref = [r, ṙ], u_ref = r̈/k for smooth references (derivatives by central difference, h = 1e-4 s). Step references use no derivatives | Guide §8.2. Without it, circle tracking reached 21 mm RMSE from structural lag. With it, PID reaches 2.1 mm |
| D10 | 2026-09-23 | Metrics compare the ball against the reference evaluated at each 1 ms log instant, not the 20 ms held value | The held value created an artificial sawtooth error of about 1.3 mm on the circle |
| D11 | 2026-09-23 | Velocity for PID and LQR-diff comes from a 40 ms first-order-filtered backward difference. LQR-kf uses the steady-state Kalman filter | Guide §8.1 (no unfiltered differentiation) |
| D12 | 2026-09-23 | **Truth plant = full rotating-plate rolling model** (§6.2). It is verified to 1e-8 m against an independent inertial rigid-body simulation. The quasi-static model remains the design/linearization model, and every trial reports its deviation (A1) | Closed-loop transients showed quasi-static errors of 1–7.5 mm. An earlier γ-scaled frame-acceleration check was wrong: the spin coupling makes the Euler factor 1, not γ. It was replaced by the derived model before any result was reported |
| D13 | 2026-09-23 | eps_rot is an indicator, not a pass/fail criterion | An acceleration-level RMS criterion penalises high-frequency tilt chatter that barely moves the ball |
| D14 | 2026-09-23 | Dropped camera frames: the Kalman filter predicts only. The difference estimator holds its last value and spans the gap on the next valid frame | Guide S5 |
| D15 | 2026-09-23 | Carriage feedforward α_ff = atan(ac/g) from the measured ac. Variant **+FFp** uses the *planned* profile's ac(t + τ + Ts/2) to cancel servo lag plus ZOH delay. The Kalman filter always uses the *current* ac as its known input | Guide §8.4 (latency). Preview is legitimate only for planned carriage motion and must not be claimed for unknown disturbances |
