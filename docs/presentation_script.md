# Presentation script (Week 16, target 9 minutes)

Slides: `report/presentation.pdf`. Demo video: `report/demo_feedforward_comparison.mp4`.

| Slide | Time | Key message (say this) |
|---|---|---|
| 1 Title | 0:00–0:15 | Simulation-only project; the parameters are provisional. |
| 2 Problem | 0:15–1:05 | A ball on a tray that rides a carriage: 2 inputs, 2 outputs, open-loop unstable. The carriage acceleration is a large but *measured* disturbance, and the camera sees only position. |
| 3 Model | 1:05–2:10 | The reduced model is used for design. The full rotating-plate model is derived and verified to 1e-8 m against an independent rigid-body simulation. Analysis: controllable and observable, Jordan blocks, matched disturbance, so feedforward is possible. |
| 4 Controllers | 2:10–3:00 | PID baseline vs. LQR/LQI plus Kalman filter, with identical limits and noise. MATLAB and Python agree to 1e-11 m, and Simulink to 1e-16 m. |
| 5 Open loop | 3:00–3:40 | The level plate hits the rim in 0.9 s. Feedforward alone drifts 80 mm on the full model, so feedback is essential. |
| 6 Regulation/estimation | 3:40–4:40 | LQR is 2× faster than PID with no overshoot. With noise, the Kalman filter cuts the velocity error 3× and survives dropped frames. |
| 7 Feedforward | 4:40–5:30 | Peak ball motion 40 → 14 mm with FF, and 5.3 mm with preview of the planned profile. |
| 8 **Demo** | 5:30–6:30 | Play the 7 s video. With no control the ball reaches the rim at 0.92 s. Feedback only swings ±40 mm. Preview feedforward stays within ±5 mm. Point out the two servos and push-rods doing the tilting; the centre post is only a passive U-joint. |
| 9 MIMO robustness | 6:30–7:20 | The servo lag costs phase margin. Designing on the servo-augmented model gives 42° PM and a 133 ms delay margin. |
| 10 Grid | 7:15–7:45 | 120 nonlinear runs, 6 failures. LQI with a 120 ms servo hits the rim. A faster 20 ms servo makes every controller lose contact at t = 0⁺. The servo-aware LQG is best in 13 of 15. |
| 11 Contact | 7:45–8:15 | Does the ball keep rolling? LQR-kf ± preview: yes under both servo models. PID and LQR-diff only with command shaping (7/8, 8/8). μ_s is provisional. |
| 12 Actuators | 8:15–8:45 | Two motors are enough. At most 13° of tilt is used; ±15° never saturates. Three motors add heave, not tilt range. |
| 13 Conclusions | 8:45–9:20 | Estimation, feedforward and preview, and a servo-aware design are what matter. Next: build the gimbal and identify the servo. |

**Likely questions**

- *Why not LQI everywhere?* The integrators add overshoot and reduce phase margin. The only
  constant disturbance here is measured, and feedforward removes it.
- *Is the reduced model wrong?* It is fine for design, but fast tilt changes kick the ball at its
  centre height. That is 1–8 mm here, and it is why the truth plant is the full model.
- *Is preview cheating?* No, for a *planned* carriage trajectory. It is not claimed for unknown
  disturbances.
- *Why is there a centre post?* It is a passive universal joint that carries the plate and sets the
  tilt axes. The two servos (via push-rods) create the tilt.
- *How do you know the simulations are right?* Two independent implementations agree to 1e-11 m.
  Closed-form limiting cases, an inertial-frame check of the full model, toolbox gain and margin
  checks, and 158 unit tests back that up.
