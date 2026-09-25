# P2 bench-test purchase note (approved 2026-09-24; not ordered)

**Approved:** one of each, for comparative bench characterisation (protocol P2), subject to reasonable
price and availability. The matched pair for the tray is bought only after P2. Nothing has been
ordered: the author places the order.

| Servo | Why | Manufacturer data (not simultaneous capability) | Price seen |
|---|---|---|---|
| Feetech ST-3025-C001 ("STS3025BL") | Bus servo with feedback and a published rated torque | 12 V; stall 20 kg·cm; rated 6.5 kg·cm (0.64 N·m); 0.059 s/60°; brushless; stall current 4.4 A | Not checked: get a quote |
| Savöx SB-2274SG+ | Fast conventional PWM benchmark | 7.4 / 8.4 V: 25 / 30 kg·cm, 0.08 / 0.07 s/60°; brushless; stall current 8.4 A | €104.95 incl. VAT (manufacturer shop, 2026-09-24) |

The requirement point B (0.35 N·m while moving at 7.6 rad/s, 40 mm horn) is about 3.6 kg·cm. The
Feetech's rated torque exceeds that, but this does **not** show it can deliver it at 7.6 rad/s. P2 T6
determines that.

## Before ordering, confirm

- **Output spline and horn:**
  - The Savöx uses a 25T 6.0 mm spline.
  - The Feetech output and its mounting pattern are to be confirmed from the product documentation.
  - Each needs a metal, clamping horn with a joint hole at 40 mm (and 35 mm for the alternative).
- **Feetech:** voltage variant (12 V) and the interface kit. It needs a TTL half-duplex bus adapter
  (USB to half-duplex serial) and the manufacturer's configuration software.
- **Savöx:** operating voltage 7.4 or 8.4 V (test at the voltage the tray will use) and its accepted
  PWM frame rates. These are not published, so P2 T7 measures them.
- **Availability and delivery time.**

## Bench accessories (requirements, not products)

| Item | Requirement |
|---|---|
| 12 V supply (Feetech) | ≥ 5 A continuous, with a bulk capacitor at the servo |
| 7.4–8.4 V supply (Savöx) | ≥ 10 A peak (stall 8.4 A), bulk capacitor, separate from logic power |
| Controller / logger | Microcontroller with timer PWM and serial; ≥ 1 kHz logging on one clock with the angle sensor |
| Angle sensor | Absolute magnetic encoder ≥ 12 bit on the output axis, or an IMU gyro ≥ 500 Hz |
| Current and voltage sensing | Shunt or current-sense module at each servo supply |
| Temperature | Probe on the servo case |
| Load | Inertia bar (≈ 3.4 × 10⁻⁴ kg·m² at the horn: two 67 g masses at 50 mm), lever and hanging masses for 0–0.6 N·m |
| Fixture and safety | Rigid clamp, guard around the load arm, soft stops, E-stop cutting servo power |
