# Components

Nothing selected or purchased.

## Servo selection
1. Copy `servo_candidates_template.csv` to `servo_candidates.csv` and fill one row per candidate
   **from manufacturer data only**, with the source. Leave unknown fields empty; add a digitized
   torque–speed curve (`torque_Nm, speed_rad_s`, at the operating voltage) if the manufacturer gives one.
2. Run `.venv/bin/python prototype/components/servo_screening.py` (add `--horn 35` for the alternative).
3. The requirement is torque and speed at the same time (40 mm horn):
   - A: 0.20 N·m at 5.7 rad/s
   - **B: 0.35 N·m at 7.6 rad/s** (provisional screening point)
   - C: 0.59 N·m at 7.1 rad/s (without shaping)
   - also: travel ≥ ±45°, holding 0.026 N·m continuously, deadband ≤ 0.25°.
4. A "screen pass" only qualifies a candidate for bench test P2, which decides.
   - Stall torque and no-load speed are never treated as simultaneously available.
   - Values quoted at another voltage are not rescaled.

Other component requirements (ball links ≥ 25° articulation, U-joint compound angle ≥ 24°, camera,
supply, stops): `prototype/design/stationary_tray_layout_v2.md` §3, §7 and
`pivot_mount_options.md`.
