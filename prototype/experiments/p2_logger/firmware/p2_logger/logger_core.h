// P2 servo-bench logger: hardware-independent core (prototype workstream).
//
// Compiled for Teensy 4.1 by p2_logger.ino, and on the host by ../../host_test/test_core.cpp with
// SIMULATED inputs. Nothing here has run on hardware. Design candidates (not purchased or validated):
// Teensy 4.1 (3.3 V-only I/O), AS5048A SPI magnetic encoder.
//
// AS5048A SPI facts used (ams OSRAM datasheet v1-11): 16-bit frames, MSB first, SPI mode 1
// (CPOL 0, CPHA 1), clock <= 10 MHz, CSn high >= 350 ns. Command = PAR(15, even) | RWn(14, 1 = read) |
// ADDR(13:0); read-angle 0x3FFF -> frame 0xFFFF. The response to a command arrives in the NEXT
// transfer: PAR(15, even) | EF(14, error flag) | DATA(13:0). Clear Error Flag = read of 0x0001 (0x4001);
// NOP = 0x0000. Diagnostics+AGC 0x3FFD, magnitude 0x3FFE. Resolution 14 bit; noise 0.06 deg rms;
// INL +-0.8 deg (optimum magnet placement): nominal resolution is not system accuracy.
#pragma once
#include <stdint.h>
#include <math.h>

namespace p2 {

// ---------------------------------------------------------------- AS5048A frames
inline bool even_parity_ok(uint16_t frame) {            // total number of ones (incl. PAR) must be even
  frame ^= frame >> 8; frame ^= frame >> 4; frame ^= frame >> 2; frame ^= frame >> 1;
  return (frame & 1u) == 0u;
}
inline uint16_t as5048_read_cmd(uint16_t addr) {
  uint16_t f = (uint16_t)(0x4000u | (addr & 0x3FFFu));
  if (!even_parity_ok(f)) f |= 0x8000u;                 // set PAR so the whole frame has even parity
  return f;
}
const uint16_t AS5048_ANGLE = 0x3FFF, AS5048_CLEAR_ERR = 0x0001, AS5048_DIAG_AGC = 0x3FFD, AS5048_MAG = 0x3FFE;
const uint16_t AS5048_NOP = 0x0000;

struct AngleReading { uint16_t raw; bool parity_ok; bool error_flag; };
inline AngleReading as5048_decode(uint16_t resp) {
  return AngleReading{ (uint16_t)(resp & 0x3FFFu), even_parity_ok(resp), (resp & 0x4000u) != 0u };
}
inline float raw_to_deg(uint16_t raw, uint16_t zero_raw, int sign) {    // wrapped to (-180, 180]
  int32_t d = (int32_t)raw - (int32_t)zero_raw;
  while (d > 8192) d -= 16384;
  while (d <= -8192) d += 16384;
  return sign * d * (360.0f / 16384.0f);
}

// ---------------------------------------------------------------- log record (little-endian, packed)
enum Flags : uint16_t {
  F_ENC_PARITY = 1u << 0, F_ENC_ERRFLAG = 1u << 1, F_ENC_STALE = 1u << 2,
  F_SAFE_TEMP = 1u << 3, F_SAFE_CURRENT = 1u << 4, F_SAFE_DISAGREE = 1u << 5, F_SAFE_ESTOP = 1u << 6,
  F_OUTPUT_OFF = 1u << 7, F_TEMP_STALE = 1u << 8, F_SAFE_STALL = 1u << 9,
};
#pragma pack(push, 1)
struct Record {                  // 32 bytes
  uint32_t t_us;                 // sample time, microseconds since start (one clock for everything)
  uint32_t seq;                  // sample counter (gaps reveal missed ticks)
  float cmd_deg;                 // command in effect during this sample
  float angle_deg;               // encoder angle (zero and sign applied); last good value if stale
  uint16_t enc_raw;              // raw 14-bit angle
  uint16_t flags;                // Flags
  float bus_V, current_A, temp_C;
};
struct FileHeader {              // 32 bytes
  char magic[4];                 // "P2LG"
  uint16_t version, record_size;
  uint32_t period_us;
  uint16_t enc_zero_raw; int16_t enc_sign;
  char servo_id[16];
};
#pragma pack(pop)
static_assert(sizeof(Record) == 32, "record size");
static_assert(sizeof(FileHeader) == 32, "header size");

// ---------------------------------------------------------------- command schedule
struct Step { uint32_t t_us; float cmd_deg; };
class Schedule {
 public:
  Schedule(const Step* s, int n) : s_(s), n_(n), i_(0) {}
  float at(uint32_t t_us) {                              // piecewise-constant (ZOH) playback
    while (i_ + 1 < n_ && s_[i_ + 1].t_us <= t_us) ++i_;
    return s_[i_].cmd_deg;
  }
  bool done(uint32_t t_us) const { return t_us >= s_[n_ - 1].t_us; }
 private:
  const Step* s_; int n_, i_;
};

// ---------------------------------------------------------------- safety
struct SafetyLimits {
  float temp_stop_C = 60.0f;        // conservative choice (not a manufacturer rating)
  float current_stop_A = 5.0f;      // set per servo/supply (Feetech 5 A, Savox 9 A)
  float disagree_deg = 5.0f;        // |angle - command| after the settle window
  uint32_t disagree_after_us = 500000;
  uint32_t stall_max_us = 2000000;  // continuous over-current allowed only this long (T10)
};
class Safety {
 public:
  explicit Safety(const SafetyLimits& L) : L_(L) {}
  // returns flags to set; tripped() latches until reset()
  uint16_t check(uint32_t t_us, float cmd, float angle, bool angle_valid, float current, float temp, bool estop) {
    uint16_t f = 0;
    if (cmd != last_cmd_) { last_cmd_ = cmd; cmd_change_us_ = t_us; }
    if (temp >= L_.temp_stop_C) f |= F_SAFE_TEMP;
    if (current >= L_.current_stop_A) {
      if (!over_) { over_ = true; over_since_ = t_us; }
      if (t_us - over_since_ >= L_.stall_max_us) f |= F_SAFE_STALL;
    } else {
      over_ = false;
    }
    if (current >= 1.5f * L_.current_stop_A) f |= F_SAFE_CURRENT;       // hard over-current, immediate
    if (angle_valid && t_us - cmd_change_us_ >= L_.disagree_after_us && fabsf(angle - cmd) > L_.disagree_deg)
      f |= F_SAFE_DISAGREE;
    if (estop) f |= F_SAFE_ESTOP;
    latched_ |= f;
    return f;
  }
  bool tripped() const { return latched_ != 0; }
  uint16_t latched() const { return latched_; }
  void reset() { latched_ = 0; over_ = false; }
 private:
  SafetyLimits L_;
  uint16_t latched_ = 0;
  float last_cmd_ = NAN;
  uint32_t cmd_change_us_ = 0, over_since_ = 0;
  bool over_ = false;
};

// ---------------------------------------------------------------- one logger tick
struct Inputs {                  // what the hardware layer measured this tick
  uint16_t enc_resp;             // AS5048A response frame to the previous read-angle command
  bool enc_new;                  // a transfer happened this tick
  float bus_V, current_A;
  float temp_C; bool temp_new;
  bool estop;
};
class Core {
 public:
  Core(Schedule sched, const SafetyLimits& L, uint16_t zero_raw, int sign)
      : sched_(sched), safety_(L), zero_(zero_raw), sign_(sign) {}
  // Called once per 1 ms tick. Returns the record; *out_cmd is the command to send (NAN = disable output).
  Record tick(uint32_t t_us, const Inputs& in, float* out_cmd) {
    Record r{};
    r.t_us = t_us; r.seq = seq_++;
    uint16_t flags = 0;
    bool valid = false;
    if (in.enc_new) {
      AngleReading a = as5048_decode(in.enc_resp);
      if (!a.parity_ok) flags |= F_ENC_PARITY;
      if (a.error_flag) flags |= F_ENC_ERRFLAG;
      if (a.parity_ok && !a.error_flag) { last_raw_ = a.raw; have_angle_ = true; valid = true; }
    }
    if (!valid) flags |= F_ENC_STALE;
    if (in.temp_new) last_temp_ = in.temp_C; else flags |= F_TEMP_STALE;
    float cmd = sched_.at(t_us);
    float ang = have_angle_ ? raw_to_deg(last_raw_, zero_, sign_) : NAN;
    flags |= safety_.check(t_us, cmd, ang, valid, in.current_A, last_temp_, in.estop);
    if (safety_.tripped()) { flags |= F_OUTPUT_OFF | safety_.latched(); *out_cmd = NAN; } else { *out_cmd = cmd; }
    r.cmd_deg = cmd; r.angle_deg = ang; r.enc_raw = last_raw_; r.flags = flags;
    r.bus_V = in.bus_V; r.current_A = in.current_A; r.temp_C = last_temp_;
    return r;
  }
  bool needs_error_clear(const Record& r) const { return (r.flags & F_ENC_ERRFLAG) != 0; }
 private:
  Schedule sched_;
  Safety safety_;
  uint16_t zero_; int sign_;
  uint32_t seq_ = 0;
  uint16_t last_raw_ = 0; bool have_angle_ = false;
  float last_temp_ = NAN;
};

}  // namespace p2
