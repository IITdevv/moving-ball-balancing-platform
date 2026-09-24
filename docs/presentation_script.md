# Presentation script (target 9:00)

Slides: `report/presentation.pdf` (12 main slides, 4 backup slides). Demo video:
`report/demo_feedforward_comparison.mp4` (7 s, H.264). Every number below is on a slide and comes from
the generated results; nothing here is a hardware measurement.

Speak to the idea on each slide, not the text. The "why" column is what the professor should remember.

| Slide | Time | Say (key points) | Why it matters |
|---|---|---|---|
| 1 Title | 0:00–0:15 | A simulation study. All physical parameters are nominal assumptions. | Sets the scope before any number appears. |
| 2 Problem | 0:15–1:00 | Two tilt inputs, two camera outputs. The carriage acceleration, up to 2 m/s², pushes the ball, but it is measured. The camera gives only position. | Three control problems in one: unstable MIMO plant, estimation, and disturbance rejection. |
| 3 Model | 1:00–2:05 | The reduced model gives ẍ = γ(g sin α − a_c cos α), with γ = 5/7 for a rolling solid sphere. Linearized, each axis is a double integrator: eigenvalues zero, Jordan blocks, so any velocity error grows without bound. It is controllable and observable, and a_c enters exactly where the tilt does, so tan α = a_c/g cancels it. The full rotating-plate model adds the plate's rotation and is the truth plant. It is checked against an independent rigid-body simulation to 1e-8 m. | The reduced model is linear enough to design with. The full model is needed because fast tilting moves the ball by up to 8 mm in ways the reduced model misses. |
| 4 Controllers | 2:05–2:55 | PID baseline by pole placement. LQR with Bryson weights. LQI adds integrators. A Kalman filter estimates velocity. FF and preview FF. LQRs-kf is designed with the servo included. Verification: MATLAB and Python were written independently; 330 trajectories agree to 2e-14 m; 124 + 40 unit tests. | Two independent implementations agreeing shows the code does what the equations say. It does not show that the model matches a real tray. |
| 5 Open loop | 2:55–3:30 | The level plate loses the ball at 0.92 s. Feedforward alone: 18 mm on the reduced model, 80 mm on the full model. | Feedforward cannot replace feedback, and the reduced model is not a safe truth model. |
| 6 Regulation, estimation | 3:30–4:20 | Without noise, LQR settles in about 1 s with no overshoot; PID needs 2.3 s with 24 % overshoot (its zero). With 1 mm noise, the Kalman velocity error is 8–10 mm/s vs 27–29 for differencing, and LQR-kf rides through dropped frames. | The estimator matters as much as the control law. |
| 7 Feedforward | 4:20–5:05 | Feedback alone: 40.3 mm. Feedforward: 14.4 mm. Preview by τ + T_s/2 = 50 ms: 5.3 mm, no saturation. | Feedforward handles a measured, matched disturbance. Preview removes the servo and hold delay, and is allowed because the carriage motion is planned. |
| 8 Demo | 5:05–5:50 | Play the video. Left: no control, rim at 0.92 s. Middle: feedback only, ±40 mm. Right: preview FF, ±5 mm. The two servos and push-rods do the tilting; the centre post is a passive joint. | Shows slide 7 as motion. **If the video fails:** go to backup slides 1–4 (t = 0.93, 1.53, 3.53, 6.00 s) and read the ball positions in each title. |
| 9 MIMO robustness | 5:50–6:35 | Loop broken at the plant input with the servo. Designs on the ideal model keep 26–34° phase margin. Designing on the servo-augmented model gives 42°, M_s = 1.71 and a 133 ms delay margin. PID goes unstable at three samples of latency. | The servo, not the ball, limits robustness. |
| 10 Uncertainty grid | 6:35–7:20 | 120 nonlinear runs, 6 fail. A slow 120 ms servo makes LQI hit the rim. A faster 20 ms servo makes three controllers lose contact and LQI slip at t = 0⁺ from a 50 mm offset. The servo-aware design is best in 13 of 15 carriage-move conditions. The grid uses only the first-order servo. | The servo model is the dominant uncertainty: identify it first. |
| 11 Contact, friction | 7:20–8:15 | We recover the normal force and the friction needed to roll. Failure if the contact unloads or the friction demand exceeds the assumed μ_s = 0.2. The first-order servo hides impulses, so all 71 trials were rerun with a bounded-acceleration servo: failures went from 4 to 17. LQR-kf with or without preview never fails with nominal parameters. PID and LQR-diff fail from command chatter; command shaping fixes that for 3–9 % more RMSE. | A simulated controller that balances the ball is not automatically physically realizable. |
| 12 Conclusions | 8:15–9:00 | Left column: what the simulation shows. Right column: what only an experiment can settle: servo dynamics, friction (the margin is small: 0.185 needed vs 0.2 assumed), camera noise and latency, then stationary and moving tests. | Separates what was shown from what is assumed. |

## Timing checks
- The video runs 7 s. Play it once; replay only if there is time left.
- If you are behind at slide 9, shorten slides 9 and 10 to one sentence each ("the servo costs phase
  margin; a servo-aware design recovers it" and "6 of 120 fail; the servo is the main uncertainty").
- Slide 11 is the most important message after feedforward. Do not cut it.

For likely questions, see `docs/viva_preparation.md`.
