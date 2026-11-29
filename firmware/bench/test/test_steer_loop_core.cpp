// Host test for firmware/bench/src/steer_loop_core.h -- run: firmware/bench/test/run_host_tests.sh
// The plant is a crude steering motor: effort is a SPEED command (02_steering_design 7.10 #8),
// with a deadband and a first-order lag. It is not the car; it is enough to catch sign, clamp,
// windup and stall mistakes before anything moves on the bench.
#include <cstdio>
#include <cmath>
#include "../src/steer_loop_core.h"

using namespace steer;
static int g_pass = 0, g_fail = 0;
#define CHECK(c, msg) do { if (c) { ++g_pass; } else { ++g_fail; std::printf("FAIL  %s  (%s:%d)\n", msg, __FILE__, __LINE__); } } while (0)

struct Plant {
  float ang = 0, vel = 0;
  float gain = 200.0f * kDeg;   // rad/s per unit effort beyond the deadband
  float deadband = 0.05f;
  float tau = 0.05f;            // motor lag
  float lo = -14.0f * kDeg, hi = 14.0f * kDeg;  // mechanical stops (the measured ~14 deg)
  bool blocked = false;
  void Step(float effort, float dt) {
    float e = 0;
    if (effort > deadband) e = effort - deadband;
    if (effort < -deadband) e = effort + deadband;
    const float target = blocked ? 0.0f : gain * e;
    vel += (target - vel) * dt / tau;
    ang += vel * dt;
    if (ang > hi) { ang = hi; vel = 0; }
    if (ang < lo) { ang = lo; vel = 0; }
  }
};

static void Run(SteerLoop& L, Plant& P, float sp, float secs, StepMeter* m = nullptr, LoopOut* last = nullptr) {
  const float dt = 0.005f;
  for (int i = 0; i < (int)(secs / dt); ++i) {
    LoopOut o = L.Update(sp, P.ang, dt);
    P.Step(o.effort, dt);
    if (m) m->Update(P.ang, dt);
    if (last) *last = o;
  }
}

int main() {
  // RawToRad: wrap at the seam, sign of k
  CHECK(fabsf(RawToRad(2048 + 100, 2048, 360.0f / 4096) - 100 * 360.0f / 4096 * kDeg) < 1e-6f, "raw->rad basic");
  CHECK(fabsf(RawToRad(10, 4090, 360.0f / 4096) - 16 * 360.0f / 4096 * kDeg) < 1e-6f, "raw->rad across 4095->0 seam");
  CHECK(fabsf(RawToRad(4090, 10, 360.0f / 4096) + 16 * 360.0f / 4096 * kDeg) < 1e-6f, "raw->rad across 0->4095 seam");
  CHECK(RawToRad(2148, 2048, -360.0f / 4096) < 0, "negative k flips the sign");

  // AngleTrust
  {
    AngleTrust t; uint32_t us = 0;
    t.Update(true, 0.01f, us); CHECK(!t.ok(), "not trusted at boot");
    for (int i = 0; i < 45; ++i) { us += 5000; t.Update(true, 0.01f, us); }
    CHECK(t.ok(), "trusted after 200 ms of good samples");
    us += 5000; t.Update(false, 0.01f, us); CHECK(!t.ok(), "bus/magnet failure -> untrusted at once");
    for (int i = 0; i < 30; ++i) { us += 5000; t.Update(true, 0.01f, us); }
    CHECK(!t.ok(), "still untrusted 150 ms after recovery");
    for (int i = 0; i < 20; ++i) { us += 5000; t.Update(true, 0.01f, us); }
    CHECK(t.ok(), "trusted again after 200 ms");
    us += 5000; t.Update(true, 0.01f + 4 * kDeg, us); CHECK(!t.ok(), "4 deg jump in one tick -> untrusted");
    AngleTrust t2; t2.Update(true, NAN, 0); CHECK(!t2.ok(), "NaN untrusted");
    AngleTrust t3; for (int i = 0; i < 60; ++i) t3.Update(true, 30 * kDeg, i * 5000u);
    CHECK(!t3.ok(), "30 deg is physically impossible -> untrusted");
  }

  // Closed loop on the simulated motor: 10 deg step with P+D, then a little I
  {
    SteerLoop L; L.soft_limit_rad = 13.0f * kDeg; L.g.kp = 3.0f; L.g.kd = 0.05f; L.g.ki = 0.0f; L.g.effort_max = 0.35f;
    Plant P; L.Reset(P.ang);
    StepMeter m; m.Start(0, 10 * kDeg, 2.0f);
    Run(L, P, 10 * kDeg, 2.0f, &m);
    std::printf("  P+D   : rise %.0f ms  overshoot %.1f %%  steady %.2f deg (max %.2f)\n",
                m.rise_s() * 1000, m.overshoot_pct(), m.ss_mean_deg(), m.ss_max_deg());
    CHECK(m.rise_s() > 0 && m.rise_s() < 0.4f, "P+D reaches 90 % of a 10 deg step within 400 ms");
    CHECK(m.overshoot_pct() < 15.0f, "P+D overshoot < 15 %");
    // with a deadband, P alone leaves an offset; I removes it
    L.g.ki = 2.0f;
    StepMeter m2; m2.Start(10 * kDeg, 0, 3.0f);
    Run(L, P, 0, 3.0f, &m2);
    std::printf("  P+I+D : rise %.0f ms  overshoot %.1f %%  steady %.2f deg (max %.2f)\n",
                m2.rise_s() * 1000, m2.overshoot_pct(), m2.ss_mean_deg(), m2.ss_max_deg());
    CHECK(m2.ss_max_deg() <= 1.0f, "P+I+D steady-state error <= 1 deg");
  }

  // Wrong effort sign must not run away silently: the plant hits its stop, and the loop
  // either clamps at the soft limit or reports a stall.
  {
    SteerLoop L; L.soft_limit_rad = 13.0f * kDeg; L.g.kp = 3.0f; L.g.effort_max = 0.35f;
    Plant P; L.Reset(P.ang);
    LoopOut o; bool flagged = false;
    for (int i = 0; i < 400; ++i) {
      o = L.Update(5 * kDeg, P.ang, 0.005f);
      P.Step(-o.effort, 0.005f);  // inverted wiring
      if (o.at_limit || o.stall) flagged = true;
    }
    CHECK(flagged, "inverted effort sign ends in AT_LIMIT or STALL, not silence");
  }

  // Limit clamp: setpoint beyond the soft limit is clamped, no outward effort at the limit
  {
    SteerLoop L; L.soft_limit_rad = 10.0f * kDeg; L.g.kp = 3.0f;
    CHECK(fabsf(L.ClampSetpoint(20 * kDeg) - 9.5f * kDeg) < 1e-6f, "setpoint clamped 0.5 deg inside the soft limit");
    // At the limit P always points inward (the setpoint is clamped inside), so outward effort can
    // only come from D or I. Strong D while the wheel swings back toward the centre gives it.
    L.g.kd = 0.5f;
    L.Reset(12.0f * kDeg);
    LoopOut o = L.Update(20 * kDeg, 10.5f * kDeg, 0.005f);
    CHECK(o.at_limit && o.effort <= 0.0f, "no outward effort past the +soft limit");
    L.Reset(-12.0f * kDeg);
    LoopOut o2 = L.Update(-20 * kDeg, -10.5f * kDeg, 0.005f);
    CHECK(o2.at_limit && o2.effort >= 0.0f, "no outward effort past the -soft limit");
  }

  // Stall: blocked motor, big error -> STALL within ~0.5 s
  {
    SteerLoop L; L.soft_limit_rad = 13.0f * kDeg; L.g.kp = 3.0f; L.g.effort_max = 0.35f;
    Plant P; P.blocked = true; L.Reset(P.ang);
    LoopOut o; int when = -1;
    for (int i = 0; i < 200; ++i) { o = L.Update(10 * kDeg, P.ang, 0.005f); P.Step(o.effort, 0.005f); if (o.stall && when < 0) when = i; }
    CHECK(when > 0 && when * 5 <= 600, "blocked motor flagged STALL within 0.6 s");
  }

  // Integral is frozen while saturated (no windup during a long saturated move)
  {
    SteerLoop L; L.soft_limit_rad = 13.0f * kDeg; L.g.kp = 3.0f; L.g.ki = 5.0f; L.g.effort_max = 0.2f;
    Plant P; P.gain = 20.0f * kDeg; L.Reset(P.ang);   // slow motor: long saturation
    LoopOut o; Run(L, P, 12 * kDeg, 1.0f, nullptr, &o);
    CHECK(fabsf(o.i) < 0.05f, "integral stays near 0 while the output is saturated");
  }

  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
