# Servo shortlist (screening only; no servo selected)

**Status:** 2026-09-24. Values are **manufacturer data** (sources below), entered in
`servo_candidates.csv` and screened with `servo_screening.py` against the provisional 40 mm-horn
requirement: **0.35 N·m while moving at 7.6 rad/s (point B)**; A = 0.20 N·m at 5.7 rad/s;
C (no shaping) = 0.59 N·m at 7.1 rad/s. Output: `servo_candidates_screened_horn40.csv` (and `…horn35.csv`).

Stall torque and no-load speed are never combined as if both were available. With no manufacturer
torque–speed curve digitized yet, speed at the required torque comes from the **linear screen**
ω = ω₀(1 − τ/τ_stall). That is optimistic for servos whose electronics limit current, so **P2 bench
testing decides**.

## Screening result (40 mm horn)

| Candidate (voltage) | Speed margin at A / **B** / C | Verdict |
|---|---|---|
| Feetech ST-3025-C001 "STS3025BL" (12 V) | +180 % / **+91 %** / +73 % | Screen pass |
| Savöx SB-2274SG+ (7.4 V) | +111 % / **+47 %** / +39 % | Screen pass |
| Savöx SB-2274SG+ (8.4 V) | +144 % / **+72 %** / +67 % | Screen pass |
| Savöx SB-2272MG+ (8.4 V) | +423 % / **+214 %** / +106 % | Screen pass, but low torque (see risks) |
| ROBOTIS DYNAMIXEL XM430-W210-T (14.8 V) | +65 % / **+18 %** / +17 % | Screen pass, at the top of its voltage range |
| Savöx SB-2290SG (8.4 V) | +62 % / **+18 %** / +22 % | Screen pass |
| ROBOTIS DYNAMIXEL XM430-W210-T (12 V, recommended) | +32 % / **−7 %** / −9 % | Fail (7.12 < 7.64 rad/s at 0.35 N·m) |
| Feetech ST-3250-C001 "STS3250" (12 V) | +32 % / **−4 %** / −3 % | Fail (near miss) |
| Hitec D950TW (7.4 V) | +24 % / **−12 %** / −13 % | Fail (no-load speed 7.5 rad/s is already below 7.6) |

With a 35 mm horn, XM430 at 14.8 V and SB-2290SG also fail point B. This supports the 40 mm choice.

## Shortlist for P2 bench testing

| # | Candidate | Why | Interface and feedback | Rated or continuous torque | Mechanics | Electrical | Price (manufacturer shop, not a quote) | Main risks |
|---|---|---|---|---|---|---|---|---|
| 1 | **Feetech ST-3025-C001 (STS3025BL), 12 V** | Largest margin; brushless; the manufacturer gives a *rated* torque | TTL half-duplex bus (38.4 kbps–1 Mbps); feedback of position (12-bit magnetic), speed, load, current, temperature; dead band 0° (bus position command) | **Rated 6.5 kg·cm = 0.64 N·m** (stall 20 kg·cm = 1.96 N·m) | 40 × 20 × 40 mm, 89 g, steel gears, no mechanical travel limit (360°, so soft limits are needed) | Stall 4.4 A at 12 V | not checked | Needs a bus adapter; loaded speed and latency unverified |
| 2 | **Savöx SB-2274SG+, 7.4–8.4 V** | Strong margin at both voltages; standard size | PWM; no external feedback (internal potentiometer) | Not given (stall 25 / 30 kg·cm at 7.4 / 8.4 V) | 40.3 × 20.2 × 38.7 mm, 69 g, steel gears | Stall 8.4 A at 8.4 V | €104.95 | Dead band, travel and PWM update rate not published; no feedback |
| 3 | **Savöx SB-2290SG, 8.4 V** | Very high stall torque; margin at 8.4 V only | PWM; internal potentiometer | Not given (stall 70 kg·cm at 8.4 V) | 40.3 × 20.2 × 38.7 mm, 81 g, steel gears | **Stall 10.5 A** (supply sizing) | €143.95 | Speed-limited (+18 %); large stall current; dead band not published |
| 4 | **ROBOTIS DYNAMIXEL XM430-W210-T, 14.8 V** | Best-documented: published performance graph, backlash, full feedback | TTL bus up to 4.5 Mbps; position, velocity, current, temperature, voltage | Not given as a number; ROBOTIS notes that real performance follows the performance graph, not the stall rating | 28.5 × 46.5 × 34 mm, 82 g, metal gears, **backlash 0.25°** (horn) = 0.12° plate: at the deadband budget | Stall 2.7 A at 14.8 V; recommended voltage is 12 V, where it fails | $269.90 | Passes only at the top of its voltage range; backlash uses the whole deadband budget; the graph must be digitized and screened |
| 5 | **Savöx SB-2272MG+, 8.4 V** (contrast case) | Extremely fast | PWM | Not given; **stall only 10 kg·cm = 0.98 N·m** | 40.3 × 20.2 × 38.7 mm, 66 g, metal gears | Stall 8.4 A | €84.26 (clearance) | Point B is 36 % of stall and point C 61 %. The linear screen is least trustworthy this close to stall; heating likely |

**Recommendation for the bench:** test **#1 (STS3025BL) and #2 (SB-2274SG+) first.** They have the
largest margins, and between them cover a bus servo with feedback and a PWM servo. Add #4 if a
digitized performance graph confirms point B at a voltage you are willing to run.

## Checks still open for every candidate (P2 decides)

- **Loaded speed at 0.35 N·m:** no manufacturer gives it directly. The linear screen is an
  approximation.
- **Dead band and backlash:** published only for Feetech (0°, bus) and ROBOTIS (0.25° backlash).
  Target: plate ≤ 0.1°, horn ≤ 0.2–0.25°.
- **Repeatability:** not published by any of them.
- **Continuous torque:** published only by Feetech (0.64 N·m and 1.57 N·m). The simulated shaped-run
  demands are RMS 0.012 N·m, holding 0.026 N·m and peak 0.35 N·m.
- **Update rate and latency:** bus servos depend on baud rate and protocol; the PWM frame rate is
  not published for Savöx. The loop budget is ≤ 10 ms from command to motion.
- **Supply:** 12 V bus (Feetech/ROBOTIS) vs 7.4–8.4 V PWM (Savöx). Stall currents of 4.4–10.5 A per
  servo set the supply rating and wiring.
- **Mounting:** standard-size bodies (40 × 20 mm) at shafts (45, 0) and (0, 45) mm do not overlap in
  plan. Check in CAD, including the ROBOTIS body (28.5 × 46.5 mm).
- **Availability:** prices were read from the manufacturers' shop pages on 2026-09-24; stock was not
  verified.

## Sources

- Feetech ST-3025-C001: https://www.feetechrc.com/12v-30kg-metal-tooth-core-motor-magnetic-coding-double-shaft-ttl-series-steering-gear
- Feetech ST-3250-C001: https://www.feetechrc.com/562636 (series list: https://www.feetechrc.com/sts_ttl_series%20servo.html)
- Savöx SB-2274SG+: https://savox-servo.com/en/product/SB-2274SG+/
- Savöx SB-2290SG: https://savox-servo.com/en/product/SB-2290SG/
- Savöx SB-2272MG+: https://savox-servo.com/en/product/SB-2272MG+/
- ROBOTIS XM430-W210: https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/ ; price: https://en.robotis.com/shop_en/item.php?it_id=902-0125-000
- Hitec D950TW: https://hitecrcd.com/d950tw-wide-voltage-titanium-gear-25t-digital-coreless-servo/
