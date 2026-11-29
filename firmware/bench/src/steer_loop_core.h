// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// steer_loop_core.h -- the decision half of the closed_loop_check bench sketch.
//
// Plain C++, no Arduino.h, so firmware/bench/test/test_steer_loop_core.cpp can compile it on the PC
// and drive it against a simulated steering motor before anything moves on the bench.
//
// It follows the steering design (docs/01_development/01_firmware/02_steering_design.md):
//   4.3  e = setpoint - measured (rad); P on e, D on the MEASURED rate (20 Hz low-pass), I last,
//        integral clamped and frozen while the output is saturated; effort = clamp(P+I+D, +-max).
//   4.4  limit clamp (no outward effort at the soft limit), stall detection.
//   5.6  angle trust: bus, magnet, NaN, range, per-tick jump; 200 ms of good samples to clear.
// The numbers that 02_steering_design.md marks [POLICY]/[TUNE] are the defaults here too.

#pragma once

#include <math.h>
#include <stdint.h>

namespace steer {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;

inline float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// raw AS5600 counts -> road-wheel angle in rad, theta = k * (raw - c0) with the difference wrapped
// into [-2048, 2047] so a c0 near the 0/4095 seam does not produce a 360 deg jump.
inline float RawToRad(int32_t raw, int32_t c0, float deg_per_count) {
  int32_t d = raw - c0;
  while (d > 2047) d -= 4096;
  while (d < -2048) d += 4096;
  return (float)d * deg_per_count * kDeg;
}

// ---------------------------------------------------------------------------------------------
// Is this angle trustworthy?  (safety.md §2 row 9 -- never run the loop on a bad angle)
// ---------------------------------------------------------------------------------------------
class AngleTrust {
 public:
  float plausible_rad = 25.5f * kDeg;  // |angle| beyond this cannot be the road wheel
  float max_step_rad = 3.0f * kDeg;    // per 5 ms tick = 600 deg/s
  uint32_t clear_us = 200000;          // good this long before trusted again

  void Reset() { ok_ = false; have_prev_ = false; good_run_ = false; }

  void Update(bool read_ok, float rad, uint32_t now_us) {
    bool good = read_ok && !isnan(rad) && fabsf(rad) <= plausible_rad;
    if (good && have_prev_ && fabsf(rad - prev_) > max_step_rad) good = false;
    if (read_ok && !isnan(rad)) {
      prev_ = rad;
      have_prev_ = true;
    } else {
      have_prev_ = false;
    }
    if (!good) {
      ok_ = false;
      good_run_ = false;
      return;
    }
    if (!good_run_) {
      good_run_ = true;
      good_since_us_ = now_us;
    }
    if ((uint32_t)(now_us - good_since_us_) >= clear_us) ok_ = true;
  }
  bool ok() const { return ok_; }

 private:
  bool ok_ = false;
  bool have_prev_ = false;
  float prev_ = 0.0f;
  bool good_run_ = false;
  uint32_t good_since_us_ = 0;
};

// ---------------------------------------------------------------------------------------------
// Position loop with the safety rules of 4.4 applied to its output
// ---------------------------------------------------------------------------------------------
struct Gains {
  float kp = 1.0f;          // effort per rad of error (1 deg of error -> 0.0175 * kp)
  float ki = 0.0f;          // effort per rad*s
  float kd = 0.0f;          // effort per rad/s of MEASURED rate
  float effort_max = 0.30f; // |effort| cap, 1.0 = full stick
  float i_max = 0.20f;      // |integral contribution| cap (P12)
};

struct LoopOut {
  float effort = 0.0f;     // signed, in ANGLE terms: + drives the angle up (before the effort sign)
  float p = 0.0f, i = 0.0f, d = 0.0f;
  float rate_rad_s = 0.0f; // filtered measured rate
  bool at_limit = false;   // FAULT_AT_LIMIT: outward effort blocked at the soft limit
  bool stall = false;      // FAULT_STALL
};

class SteerLoop {
 public:
  Gains g;
  float soft_limit_rad = 21.5f * kDeg;  // set from the measured locks before arming
  float rate_fc_hz = 20.0f;             // D-term low-pass [TUNE]
  // stall: |effort| >= this, |rate| < this, |error| > this, for this long  [POLICY], design 4.4
  float stall_effort = 0.25f;
  float stall_rate_rad_s = 2.0f * kDeg;
  float stall_err_rad = 2.0f * kDeg;
  float stall_time_s = 0.5f;

  void Reset(float meas_rad) {
    integ_ = 0.0f;
    have_prev_ = true;
    prev_meas_ = meas_rad;
    rate_ = 0.0f;
    stall_s_ = 0.0f;
  }

  // Setpoint is clamped half a degree inside the soft limit so the loop never parks on the clamp.
  float ClampSetpoint(float sp) const {
    const float lim = soft_limit_rad - 0.5f * kDeg;
    return Clamp(sp, -lim, lim);
  }

  LoopOut Update(float sp_rad, float meas_rad, float dt_s) {
    LoopOut o;
    sp_rad = ClampSetpoint(sp_rad);
    if (!have_prev_) Reset(meas_rad);
    const float raw_rate = (meas_rad - prev_meas_) / dt_s;
    prev_meas_ = meas_rad;
    const float rc = 1.0f / (2.0f * kPi * rate_fc_hz);
    const float a = dt_s / (dt_s + rc);
    rate_ += a * (raw_rate - rate_);
    o.rate_rad_s = rate_;

    const float e = sp_rad - meas_rad;
    o.p = g.kp * e;
    o.d = -g.kd * rate_;
    const float unsat = o.p + integ_ + o.d;
    // Anti-windup: freeze the integral while the output is saturated in the direction e pushes.
    const bool saturated = fabsf(unsat) >= g.effort_max && (unsat > 0.0f) == (e > 0.0f);
    if (g.ki > 0.0f && !saturated) integ_ = Clamp(integ_ + g.ki * e * dt_s, -g.i_max, g.i_max);
    if (g.ki <= 0.0f) integ_ = 0.0f;
    o.i = integ_;
    float u = Clamp(o.p + o.i + o.d, -g.effort_max, g.effort_max);

    // Limit clamp (P6): at or past the soft limit, only effort back toward the centre is allowed.
    if ((meas_rad >= soft_limit_rad && u > 0.0f) || (meas_rad <= -soft_limit_rad && u < 0.0f)) {
      u = 0.0f;
      integ_ = 0.0f;
      o.at_limit = true;
    }

    // Stall (P7): pushing hard, not moving, still far away.
    if (fabsf(u) >= stall_effort && fabsf(rate_) < stall_rate_rad_s && fabsf(e) > stall_err_rad) {
      stall_s_ += dt_s;
    } else {
      stall_s_ = 0.0f;
    }
    o.stall = stall_s_ >= stall_time_s;
    o.effort = u;
    return o;
  }

 private:
  float integ_ = 0.0f;
  bool have_prev_ = false;
  float prev_meas_ = 0.0f;
  float rate_ = 0.0f;
  float stall_s_ = 0.0f;
};

// ---------------------------------------------------------------------------------------------
// Step-response numbers for Merge 1 (dbw.md §12 / 04-firmware.md §4.4):
//   90 % rise time <= 400 ms, overshoot <= 15 %, steady-state error <= 1.0 deg
// ---------------------------------------------------------------------------------------------
class StepMeter {
 public:
  void Start(float from_rad, float to_rad, float hold_s) {
    from_ = from_rad;
    to_ = to_rad;
    hold_ = hold_s;
    t_ = 0.0f;
    rise_s_ = -1.0f;
    peak_over_ = 0.0f;
    ss_sum_ = 0.0f;
    ss_max_ = 0.0f;
    ss_n_ = 0;
    active_ = true;
  }
  // Returns true once, on the sample that ends the hold.
  bool Update(float meas_rad, float dt_s) {
    if (!active_) return false;
    t_ += dt_s;
    const float span = to_ - from_;
    const float prog = (span != 0.0f) ? (meas_rad - from_) / span : 1.0f;  // 0 -> 1
    if (rise_s_ < 0.0f && prog >= 0.9f) rise_s_ = t_;
    if (prog - 1.0f > peak_over_) peak_over_ = prog - 1.0f;
    if (t_ >= hold_ - 0.5f) {  // last 0.5 s of the hold = steady state
      const float err = fabsf(to_ - meas_rad);
      ss_sum_ += err;
      if (err > ss_max_) ss_max_ = err;
      ++ss_n_;
    }
    if (t_ >= hold_) {
      active_ = false;
      return true;
    }
    return false;
  }
  bool active() const { return active_; }
  float rise_s() const { return rise_s_; }               // -1 = never reached 90 %
  float overshoot_pct() const { return 100.0f * peak_over_; }
  float ss_mean_deg() const { return ss_n_ ? ss_sum_ / ss_n_ / kDeg : NAN; }
  float ss_max_deg() const { return ss_max_ / kDeg; }
  float from_deg() const { return from_ / kDeg; }
  float to_deg() const { return to_ / kDeg; }

 private:
  float from_ = 0, to_ = 0, hold_ = 0, t_ = 0, rise_s_ = -1, peak_over_ = 0;
  float ss_sum_ = 0, ss_max_ = 0;
  uint32_t ss_n_ = 0;
  bool active_ = false;
};

}  // namespace steer
