// P2 servo-bench logger for Teensy 4.1 -- SKELETON (prototype workstream).
//
// STATUS: not compiled (Teensyduino is not installed in the development environment) and never run on
// hardware. The hardware-independent logic (logger_core.h) is tested on the host with simulated inputs
// (../../host_test/test_core.cpp). Board, encoder breakout, power monitor, temperature sensor and
// level shifting are DESIGN CANDIDATES to be confirmed (see ../../WIRING_TIMING.md). Teensy 4.1 I/O is
// 3.3 V only: never connect a 5 V signal directly.
//
// Timing: IntervalTimer at 1 kHz sets a flag and the sample time; loop() does one tick per flag:
//   AS5048A: two back-to-back 0xFFFF transfers (the second response is the angle latched during the
//   first, because responses arrive one transfer late) -> power monitor -> temperature (10 Hz) ->
//   core.tick() -> servo command -> record into RAM ring buffer. The SD writer drains the ring buffer
//   outside the tick. Everything is stamped with one clock (micros()).
#include <SPI.h>
#include <SD.h>
#include "logger_core.h"

using namespace p2;

// ------------------------------------------------------------------ pins (candidates; see WIRING_TIMING.md)
const int PIN_ENC_CS = 10;        // SPI0: 11 MOSI, 12 MISO, 13 SCK
const int PIN_SAVOX_PWM = 2;      // PWM-capable pin, via 3.3 V -> 5 V buffer if the servo needs it
const int PIN_ESTOP_SENSE = 23;   // reads the hardware E-stop state (the E-stop itself cuts servo power)
// Feetech: Serial1 (pins 0 RX / 1 TX) through a half-duplex adapter / level interface (to be confirmed)

// ------------------------------------------------------------------ configuration
enum ServoKind { FEETECH_BUS, SAVOX_PWM };
const ServoKind SERVO = SAVOX_PWM;                // set per test session
const uint32_t PERIOD_US = 1000;                  // 1 kHz
const uint16_t ENC_ZERO_RAW = 0;                  // from the on-fixture calibration (T1)
const int ENC_SIGN = +1;
SafetyLimits LIMITS;                              // temp 60 C, current per servo, 5 deg disagreement, 2 s stall

// Example schedule: T2 small steps (edit per test; later streamed from the host over USB)
const Step T2[] = {{0, 0.0f}, {500000, 0.25f}, {1000000, 0.0f}, {1500000, 0.5f}, {2000000, 0.0f},
                   {2500000, 1.0f}, {3000000, 0.0f}, {3500000, 2.0f}, {4000000, 0.0f}, {4500000, 0.0f}};
Core core(Schedule(T2, sizeof(T2) / sizeof(T2[0])), LIMITS, ENC_ZERO_RAW, ENC_SIGN);

// ------------------------------------------------------------------ 1 kHz tick
IntervalTimer tick_timer;
volatile bool tick_due = false;
volatile uint32_t tick_t_us = 0;
uint32_t t0_us = 0;
void on_tick() { tick_t_us = micros(); tick_due = true; }

// ------------------------------------------------------------------ AS5048A (datasheet: SPI mode 1, <= 10 MHz)
SPISettings ENC_SPI(1000000, MSBFIRST, SPI_MODE1);   // 1 MHz: 16 us per frame, margin for wiring
uint16_t enc_transfer(uint16_t cmd) {
  SPI.beginTransaction(ENC_SPI);
  digitalWriteFast(PIN_ENC_CS, LOW);
  delayNanoseconds(400);                             // tL >= 350 ns
  uint16_t r = SPI.transfer16(cmd);
  digitalWriteFast(PIN_ENC_CS, HIGH);
  SPI.endTransaction();
  delayNanoseconds(400);                             // CSn high >= 350 ns
  return r;
}

// ------------------------------------------------------------------ sensors to be implemented after part choice
bool read_power(float* V, float* I) { *V = NAN; *I = NAN; return false; }   // TODO: INA2xx-class I2C monitor
bool read_temp_if_due(uint32_t t_us, float* C) { (void)t_us; *C = NAN; return false; }  // TODO: 10 Hz sensor

// ------------------------------------------------------------------ servo outputs
void savox_write_deg(float deg) {
  // Pulse mapping from the T1 static calibration; start 1000-2000 us at 50 Hz, widen only within safe travel.
  const float us_center = 1500.0f, us_per_deg = 500.0f / 60.0f;   // PLACEHOLDER until T1
  float us = us_center + deg * us_per_deg;
  us = constrain(us, 1000.0f, 2000.0f);
  const float frame_us = 20000.0f;                                  // 50 Hz frame
  analogWrite(PIN_SAVOX_PWM, (int)(us / frame_us * 65535.0f));
}
void savox_disable() { analogWrite(PIN_SAVOX_PWM, 0); }
void feetech_write_deg(float deg) { (void)deg; /* TODO: goal-position packet per the Feetech protocol document */ }
void feetech_disable() { /* TODO: torque-off packet */ }

// ------------------------------------------------------------------ logging (RAM ring buffer -> SD)
const int RING = 4096;                                // 4 s of records
Record ring[RING];
volatile uint32_t w_idx = 0, r_idx = 0;
File logf;

void setup() {
  pinMode(PIN_ENC_CS, OUTPUT); digitalWriteFast(PIN_ENC_CS, HIGH);
  pinMode(PIN_ESTOP_SENSE, INPUT_PULLUP);
  SPI.begin();
  analogWriteResolution(16);
  analogWriteFrequency(PIN_SAVOX_PWM, 50);
  Serial.begin(115200);
  SD.begin(BUILTIN_SDCARD);
  logf = SD.open("P2LOG.BIN", FILE_WRITE);
  FileHeader h{}; memcpy(h.magic, "P2LG", 4); h.version = 1; h.record_size = sizeof(Record);
  h.period_us = PERIOD_US; h.enc_zero_raw = ENC_ZERO_RAW; h.enc_sign = ENC_SIGN;
  strncpy(h.servo_id, SERVO == SAVOX_PWM ? "SB-2274SG+" : "ST-3025-C001", 15);
  logf.write((const uint8_t*)&h, sizeof h);
  enc_transfer(as5048_read_cmd(AS5048_CLEAR_ERR));    // clear any power-up error flag
  enc_transfer(as5048_read_cmd(AS5048_ANGLE));        // prime the pipeline
  t0_us = micros();
  tick_timer.begin(on_tick, PERIOD_US);
}

void loop() {
  if (tick_due) {
    noInterrupts(); tick_due = false; uint32_t t = tick_t_us - t0_us; interrupts();
    Inputs in{};
    enc_transfer(as5048_read_cmd(AS5048_ANGLE));      // command
    in.enc_resp = enc_transfer(as5048_read_cmd(AS5048_ANGLE));   // response = angle latched at the first transfer
    in.enc_new = true;
    read_power(&in.bus_V, &in.current_A);
    in.temp_new = read_temp_if_due(t, &in.temp_C);
    in.estop = digitalReadFast(PIN_ESTOP_SENSE) == LOW;
    float cmd;
    Record rec = core.tick(t, in, &cmd);
    if (core.needs_error_clear(rec)) enc_transfer(as5048_read_cmd(AS5048_CLEAR_ERR));
    if (isnan(cmd)) { if (SERVO == SAVOX_PWM) savox_disable(); else feetech_disable(); }
    else { if (SERVO == SAVOX_PWM) savox_write_deg(cmd); else feetech_write_deg(cmd); }
    ring[w_idx % RING] = rec; w_idx++;
  }
  // drain to SD outside the tick (write in blocks)
  while (r_idx + 16 <= w_idx) {
    logf.write((const uint8_t*)&ring[r_idx % RING], 16 * sizeof(Record));
    r_idx += 16;
    if (w_idx - r_idx > RING - 64) Serial.println("WARN ring buffer near overflow");
  }
  static uint32_t last_flush = 0;
  if (millis() - last_flush > 1000) { logf.flush(); last_flush = millis(); }
}
