// Host test of the P2 logger core with SIMULATED inputs (no hardware). Build and run:
//   c++ -std=c++17 -O2 -Wall -I../firmware/p2_logger test_core.cpp -o test_core && ./test_core sim_log.bin
// The simulated servo is a first-order lag with a command delay and a deadband; the encoder frames are
// built exactly as an AS5048A would send them (even parity, error flag). These are simulated values
// used only to test the code path; they are not measurements.
#include "logger_core.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace p2;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

static uint16_t frame_from_raw(uint16_t raw, bool ef, bool corrupt_parity) {
  uint16_t f = (uint16_t)((raw & 0x3FFFu) | (ef ? 0x4000u : 0u));
  if (!even_parity_ok(f)) f |= 0x8000u;
  if (corrupt_parity) f ^= 0x0001u;                   // single bit flip -> parity error
  return f;
}
static uint16_t raw_from_deg(double deg, uint16_t zero) {
  long r = lround(deg / 360.0 * 16384.0) + zero;
  return (uint16_t)(((r % 16384) + 16384) % 16384);
}

struct SimServo {                                       // first-order + delay + deadband (degrees)
  double tau = 0.035, delay = 0.008, deadband = 0.3, theta = 0, target = 0;
  std::vector<double> hist;
  double step(double cmd, double dt) {
    hist.push_back(cmd);
    size_t lag = (size_t)llround(delay / dt);
    double d = hist.size() > lag ? hist[hist.size() - 1 - lag] : 0.0;
    if (std::fabs(d - target) >= deadband) target = d;
    theta += dt / tau * (target - theta);
    return theta;
  }
};

static void test_frames() {
  CHECK(as5048_read_cmd(AS5048_ANGLE) == 0xFFFF);        // datasheet: read angle = 0xFFFF
  CHECK(as5048_read_cmd(AS5048_CLEAR_ERR) == 0x4001);    // clear error flag
  CHECK(even_parity_ok(0x0000));                          // NOP response
  AngleReading a = as5048_decode(frame_from_raw(1234, false, false));
  CHECK(a.raw == 1234 && a.parity_ok && !a.error_flag);
  a = as5048_decode(frame_from_raw(1234, true, false));
  CHECK(a.error_flag && a.parity_ok);
  a = as5048_decode(frame_from_raw(1234, false, true));
  CHECK(!a.parity_ok);
  CHECK(std::fabs(raw_to_deg(100, 16300, +1) - (184 * 360.0f / 16384)) < 1e-4);   // wrap across zero
}

// Runs a schedule through the core with a simulated servo. Returns the records.
static std::vector<Record> run(const std::vector<Step>& steps, SafetyLimits L, double T, int stuck_after_ms,
                               double temp_ramp_C_per_s, double current_A, int parity_err_every, int ef_at_ms, int estop_at_ms) {
  Schedule sch(steps.data(), (int)steps.size());
  const uint16_t zero = 5000;
  Core core(sch, L, zero, +1);
  SimServo sv;
  std::vector<Record> out;
  uint16_t prev_frame = frame_from_raw(zero, false, false);   // pipelined: response to previous command
  float applied = 0.0f;
  int n = (int)std::lround(T * 1000);
  for (int k = 0; k < n; ++k) {
    uint32_t t = (uint32_t)k * 1000u;
    double ang = (stuck_after_ms >= 0 && k >= stuck_after_ms) ? sv.theta : sv.step(std::isnan(applied) ? sv.theta : applied, 1e-3);
    Inputs in{};
    in.enc_resp = prev_frame; in.enc_new = true;
    prev_frame = frame_from_raw(raw_from_deg(ang, zero), k == ef_at_ms, parity_err_every > 0 && k % parity_err_every == 7);
    in.bus_V = 12.0f; in.current_A = (float)current_A;
    in.temp_new = (k % 100 == 0); in.temp_C = (float)(25.0 + temp_ramp_C_per_s * k * 1e-3);
    in.estop = (estop_at_ms >= 0 && k >= estop_at_ms);
    float cmd;
    out.push_back(core.tick(t, in, &cmd));
    applied = cmd;
  }
  return out;
}

int main(int argc, char** argv) {
  test_frames();
  std::vector<Step> steps = {{0, 0.0f}, {100000, 0.2f}, {400000, 0.0f}, {700000, 0.5f}, {1000000, 0.0f},
                             {1300000, 1.0f}, {1600000, 0.0f}, {1900000, 2.0f}, {2200000, 0.0f},
                             {2500000, 10.0f}, {2800000, 0.0f}, {3100000, 0.0f}};
  SafetyLimits L;

  // 1. normal run: timing, sequence, parity errors flagged and held, one error flag, no trips
  auto r = run(steps, L, 3.1, -1, 0.0, 0.4, 250, 1500, -1);
  CHECK(r.size() == 3100);
  bool timing_ok = true, seq_ok = true;
  int parity = 0, ef = 0, trips = 0;
  for (size_t i = 0; i < r.size(); ++i) {
    if (r[i].t_us != i * 1000u) timing_ok = false;
    if (r[i].seq != i) seq_ok = false;
    if (r[i].flags & F_ENC_PARITY) ++parity;
    if (r[i].flags & F_ENC_ERRFLAG) ++ef;
    if (r[i].flags & F_OUTPUT_OFF) ++trips;
  }
  CHECK(timing_ok); CHECK(seq_ok);
  CHECK(parity == 13);                                   // k % 250 == 7 for k < 3100 (7 ... 3007), seen one tick later
  CHECK(ef == 1);
  CHECK(trips == 0);
  if (argc > 1) {                                        // write the binary log for the Python decoder test
    FileHeader h{}; std::memcpy(h.magic, "P2LG", 4); h.version = 1; h.record_size = sizeof(Record);
    h.period_us = 1000; h.enc_zero_raw = 5000; h.enc_sign = 1; std::strncpy(h.servo_id, "SIMULATED", 15);
    FILE* f = std::fopen(argv[1], "wb");
    std::fwrite(&h, sizeof h, 1, f);
    std::fwrite(r.data(), sizeof(Record), r.size(), f);
    std::fclose(f);
  }

  // 2. over-temperature: trips at 60 C and output stays off (latched)
  r = run(steps, L, 3.1, -1, 20.0, 0.4, 0, -1, -1);      // 25 C + 20 C/s -> 60 C at 1.75 s
  size_t first = r.size();
  for (size_t i = 0; i < r.size(); ++i) if (r[i].flags & F_SAFE_TEMP) { first = i; break; }
  CHECK(first >= 1700 && first <= 1800);
  bool latched = true;
  for (size_t i = first; i < r.size(); ++i) if (!(r[i].flags & F_OUTPUT_OFF)) latched = false;
  CHECK(latched);

  // 3. stuck servo: a 10 deg command held for 1.5 s while the servo is stuck -> trip 0.5 s after the step;
  //    a command change restarts the settle window (no trip while the new command is < 0.5 s old)
  std::vector<Step> hold = {{0, 0.0f}, {500000, 10.0f}, {2000000, 0.0f}, {2500000, 0.0f}};
  r = run(hold, L, 2.5, 400, 0.0, 0.4, 0, -1, -1);
  bool dis = false;
  for (auto& x : r) if (x.flags & F_SAFE_DISAGREE) { dis = true; CHECK(x.t_us >= 500000 + 500000 && x.t_us <= 1001000); break; }
  CHECK(dis);

  // 4. stall: current above the stop limit for > 2 s -> trip; brief excursions do not trip
  r = run(steps, L, 3.1, -1, 0.0, 5.5, 0, -1, -1);
  bool stall = false;
  for (auto& x : r) if (x.flags & F_SAFE_STALL) { stall = true; CHECK(x.t_us >= 2000000); break; }
  CHECK(stall);

  // 5. hard over-current (1.5 x limit) and e-stop trip immediately
  r = run(steps, L, 0.5, -1, 0.0, 8.0, 0, -1, -1);
  CHECK((r[0].flags & F_SAFE_CURRENT) && (r[0].flags & F_OUTPUT_OFF));
  r = run(steps, L, 0.5, -1, 0.0, 0.4, 0, -1, 250);
  CHECK(!(r[249].flags & F_OUTPUT_OFF) && (r[250].flags & F_SAFE_ESTOP) && (r[250].flags & F_OUTPUT_OFF));

  std::printf(failures ? "%d FAILURES\n" : "ALL CORE TESTS PASSED\n", failures);
  return failures ? 1 : 0;
}
