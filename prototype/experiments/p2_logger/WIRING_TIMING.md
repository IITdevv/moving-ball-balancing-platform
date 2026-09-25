# P2 logger: wiring and timing plan (design candidates, not purchased or validated)

**Status:** plan for review, 2026-09-24.
- **Candidates:** Teensy 4.1 as the logger/controller, and an AS5048A-based SPI magnetic encoder board
  as the independent output-angle reference.
- Nothing is purchased, wired or validated. The **exact board, encoder breakout, magnet mounting and
  signal levels must be confirmed** before wiring (§5).

**Sources for the facts used:**
- PJRC Teensy 4.1 specifications: 600 MHz; **"3.3V Only" digital inputs: signals higher than 3.3 V may
  damage the Teensy**; 8 serial ports, 2 SPI, 3 I²C; PWM pins; built-in SD card over SDIO.
- ams OSRAM AS5048A/AS5048B datasheet v1-11:
  - SPI, 16-bit frames, mode 1, clock ≤ 10 MHz, CSn high ≥ 350 ns;
  - read-angle frame 0xFFFF, with the response in the next transfer;
  - 14-bit resolution; 0.06° rms noise; non-linearity ±0.8° with optimum magnet placement (±1.2° with
    500 µm displacement and temperature);
  - 11.25 kHz internal sampling; about 100 µs propagation delay;
  - 5 V supply via its internal LDO or 3.3 V supply; digital I/O thresholds referenced to the 3.0–3.6 V
    core supply.

## 1. Block diagram

```
                 +------------------------ bench PSU A (servo) --+-- fuse -- E-stop contactor -- SERVO V+
                 |                                               |
   host PC  <-USB->  Teensy 4.1 (3.3 V logic)                    +-- power monitor (shunt) --+
                 |   SPI0  ----------------------------------> AS5048A breakout (encoder)  |
                 |   Serial1 (0 RX / 1 TX) -- half-duplex/level interface --> Feetech bus |
                 |   PWM pin 2 -- 3.3->5 V buffer (if needed) --> Savox signal            |
                 |   I2C (18 SDA / 19 SCL) --> power monitor (bus V, current)  <----------+
                 |   temperature sensor on the servo case (<= 10 Hz)
                 |   pin 23 <-- E-stop state sense (contactor aux / divider to 3.3 V)
                 |   built-in SD card: binary log
                 +-- logic supply (USB or separate 5 V), common ground with servo supply
```

## 2. Pin plan (Teensy 4.1 candidate)

| Function | Pins | Level check before wiring |
|---|---|---|
| AS5048A SPI | CS 10, MOSI 11, MISO 12, SCK 13 | Breakout supplied at 3.3 V (or 5 V with a 3.3 V core). Confirm that MISO swings to 3.3 V **max** on the chosen breakout |
| Feetech ST-3025 bus | Serial1: RX 0, TX 1 via a half-duplex interface | **Unknown bus signal level.** Confirm from the manufacturer adapter or servo documentation. If it exceeds 3.3 V, use a level-shifting half-duplex interface; never connect the bus line straight to Teensy pins |
| Savöx SB-2274SG+ signal | PWM pin 2 (FlexPWM) | **Input threshold not published.** Measure whether 3.3 V pulses are recognised. If not, or to be safe, buffer to 5 V with a 3.3 V-input-compatible 5 V buffer (e.g. an HCT/AHCT-type gate powered at 5 V) |
| Power monitor | I²C 18 SDA, 19 SCL (Wire) | Candidate: an INA2xx-class shunt monitor (bus voltage + current), to be selected; pull-ups to 3.3 V |
| Temperature | one I²C/1-Wire/analog input | Candidate sensor to be selected; sampled ≤ 10 Hz, logged with a stale flag between readings |
| E-stop sense | pin 23 (INPUT_PULLUP) | Sense only; the E-stop itself cuts servo power in hardware. Divide or isolate any voltage > 3.3 V |
| PWM loop-back (latency) | a free input-capture pin wired to the PWM output (or the Feetech TX line) | Timestamps the actual pulse edge, separating the PWM frame delay from the servo response in T7 |

## 3. Timing per 1 kHz tick (estimates to be verified with a scope and the loop-back pin)

| Step | Estimate |
|---|---|
| IntervalTimer interrupt: set flag, stamp micros() | < 1 µs |
| AS5048A: two 16-bit transfers at 1 MHz (with ≥ 400 ns CS spacing) | ≈ 35 µs |
| Power monitor I²C read at 400 kHz (two registers) | ≈ 100–150 µs (depends on the part) |
| Temperature (every 100th tick) | part-dependent; must not block (non-blocking or started early) |
| `Core::tick` (decode, safety, schedule) | a few µs |
| Servo output: PWM duty update, or a Feetech packet queued on the UART (≈ 13 bytes at 1 Mbps ≈ 130 µs, non-blocking) | < 5 µs CPU |
| Record into the RAM ring buffer | < 1 µs |
| **Total per tick** | **≈ 0.2–0.3 ms of 1 ms** |
| SD card drain (outside the tick, 16-record blocks) | 32 kB/s |

**Angle timing:** the logged angle is the sensor value latched at the first SPI transfer of the tick,
about 100 µs after the magnet was at that angle (sensor propagation delay).

**Command timing:** the logged command is the value in effect from that tick.
- For the Savöx at 50 Hz, the physical pulse can lag the command by up to one PWM frame (20 ms). That
  is why the loop-back input timestamps the pulse edge.
- For the Feetech, the packet transmission time is added.

## 4. Log record (`logger_core.h`; decoder `tools/p2_decode_log.py`)

- **File header (32 bytes):** "P2LG", version, record size, period, encoder zero, encoder sign,
  servo ID.
- **Record (32 bytes, little-endian):** t_us, seq, cmd_deg, angle_deg, enc_raw, flags, bus_V,
  current_A, temp_C.
- **Flags:**
  - encoder parity, encoder error flag, stale encoder or temperature;
  - safety: temperature, over-current, disagreement, E-stop, stall;
  - output off.
- **Safety** (latched; output disabled until reset):
  - case temperature ≥ 60 °C;
  - current ≥ the stop limit for > 2 s (stall), or ≥ 1.5× the limit immediately;
  - |angle − command| > 5° once 0.5 s have passed since the last command change;
  - E-stop.

## 5. Checks before wiring (open)

1. Exact Teensy 4.1 board and a 3.3 V-safe breakout for the encoder: confirm its supply option and
   MISO level.
2. Magnet: diametrically magnetised. The datasheet's accuracy figures assume an N35H magnet
   Ø8 × 3 mm with about 2 mm air gap. Specify it for the mount, and centre it on the output axis
   (the datasheet quotes ±1.2° with 500 µm displacement).
3. Encoder mounting on the fixture: coaxial with the servo output (shaft extension or drum),
   rigidly referenced to the servo body.
4. **On-fixture calibration of the encoder:** compare against a reference, e.g. known indexed angles
   or a dial-indexed fixture, and record the non-linearity. The nominal 14-bit resolution is not
   accuracy. Short-range repeatability, which matters for deadband and backlash, is limited by
   ≈ 0.06° rms noise.
5. Feetech bus signal level and protocol document (goal-position and torque-off packets, read-back).
6. Savöx input threshold (does 3.3 V work?), accepted PWM frame rates and the pulse-width range. The
   last two are measured in T1/T7 with a safe travel limit.
7. Power monitor and temperature sensor part choice. Then write their drivers (placeholders in
   `p2_logger.ino`).
8. Common ground; fusing; the E-stop contactor rating for the servo supply current.

## 6. Software status

| Item | Status |
|---|---|
| `firmware/p2_logger/logger_core.h` | Written. **Host-tested with simulated inputs** (`host_test/test_core.cpp`): AS5048A frame and parity handling, 1 kHz timestamps and sequence, safety trips, schedule playback, binary log |
| `firmware/p2_logger/p2_logger.ino` | Skeleton. **Not compiled** (no Teensyduino here) and never run on hardware. Power, temperature and Feetech-protocol functions are placeholders |
| `tools/p2_decode_log.py` | Written. Decodes the binary log into the P2 CSV. Tested on the simulated log, end to end through `p2_analysis.py` |
