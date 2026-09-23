# Decision log

| # | Date | Decision | Rationale / status |
|---|---|---|---|
| D1 | 2026-09-23 | Model rigor: **quasi-static orientation model** (guide §6.1 option ii), with an `eps_rot` validity bound | Adequate for a course-level MIMO design. The rotating-frame terms are bounded rather than modelled. The full Lagrangian model is deferred |
| D2 | 2026-09-23 | Tilt mechanism: **two-axis gimbal**. The outer axis ∥ world Y gives α; the inner axis ∥ x_T gives β | Gives exact, simple kinematics R = R_Y(α)R_x(−β) |
| D3 | 2026-09-23 | Tray x_T ∥ carriage travel X | Puts ac mainly in the x channel |
| D4 | 2026-09-23 | Ball: **solid steel, Ø25 mm**, γ = 5/7 | A hollow ball (γ = 3/5) is kept as a robustness case |
| D5 | 2026-09-23 | Provisional numbers: plate 0.20 m, tilt ±15°, camera 50 Hz with 1 mm noise, servo τ = 40 ms at 8 rad/s, carriage travel 0.5 m, 0.5 m/s, 2 m/s², 20 m/s³ | All labelled **provisional** in `config/parameters.json` |
| D6 | 2026-09-23 | MATLAB is the source of truth and Python is the independent cross-check. The closed loop uses fixed-step RK4 (1 ms) with the controller at 50 Hz (ZOH) in both languages. Noise sequences are generated once and shared through CSV files | This gives a bit-for-bit comparable algorithm, so any cross-language differences reflect implementation errors only |
| D7 | 2026-09-23 | Python code lives in one package, `python/bbp/`, instead of separate `python/models`, `python/controllers` and so on | Simpler imports. The modules mirror the MATLAB folders |
| D8 | 2026-09-23 | Controllers are designed on the **ideal 4-state model** and evaluated on the **servo 6-state nonlinear plant** with saturation | This is stated in each result. An augmented-plant LQR is added only if robustness requires it |
