// Step response of steer_loop_core.h on the SAME simulated motor the host test uses (not the car).
// build + run: g++ -std=c++17 -O1 -o /tmp/sim_step firmware/bench/test/sim_step.cpp && /tmp/sim_step > sim_step.csv
// plot:        python3 firmware/bench/tools/plot_sim_step.py sim_step.csv step.png
#include <cstdio>
#include <cmath>
#include "../src/steer_loop_core.h"
using namespace steer;
struct Plant {
  float ang = 0, vel = 0, gain = 200.0f * kDeg, deadband = 0.05f, tau = 0.05f;
  float lo = -14.0f * kDeg, hi = 14.0f * kDeg; bool blocked = false;
  void Step(float effort, float dt) {
    float e = 0; if (effort > deadband) e = effort - deadband; if (effort < -deadband) e = effort + deadband;
    const float target = blocked ? 0.0f : gain * e; vel += (target - vel) * dt / tau; ang += vel * dt;
    if (ang > hi) { ang = hi; vel = 0; } if (ang < lo) { ang = lo; vel = 0; }
  }
};
int main() {
  const float dt = 0.005f;
  SteerLoop L; L.soft_limit_rad = 13.0f * kDeg; L.g.kp = 3.0f; L.g.ki = 2.0f; L.g.kd = 0.05f; L.g.effort_max = 0.35f;
  Plant P; L.Reset(P.ang);
  const float seq[] = {0, 10, 0, -10, 0};
  std::printf("phase,t,sp_deg,ang_deg,effort,stall\n");
  float t = 0;
  for (int k = 0; k < 5; ++k) {
    StepMeter m; m.Start(P.ang, seq[k] * kDeg, k == 0 ? 0.5f : 2.0f);
    for (int i = 0; i < (int)((k == 0 ? 0.5f : 2.0f) / dt); ++i) {
      LoopOut o = L.Update(seq[k] * kDeg, P.ang, dt); P.Step(o.effort, dt); m.Update(P.ang, dt); t += dt;
      std::printf("step,%.3f,%.3f,%.4f,%.4f,%d\n", t, seq[k], P.ang / kDeg, o.effort, (int)o.stall);
    }
    if (k) std::fprintf(stderr, "step %+.0f -> %+.0f : rise %.0f ms, overshoot %.1f %%, steady mean %.2f deg (max %.2f)\n",
                        seq[k - 1], seq[k], m.rise_s() * 1000, m.overshoot_pct(), m.ss_mean_deg(), m.ss_max_deg());
  }
  // blocked wheel: the loop must flag STALL and the sketch cuts the effort (disarm)
  SteerLoop L2; L2.soft_limit_rad = 13.0f * kDeg; L2.g = L.g; Plant Q; Q.blocked = true; L2.Reset(Q.ang);
  bool disarmed = false; float t2 = 0;
  for (int i = 0; i < 300; ++i) {
    LoopOut o = L2.Update(10 * kDeg, Q.ang, dt); if (o.stall && !disarmed) { disarmed = true; std::fprintf(stderr, "stall flagged at %.0f ms\n", t2 * 1000); }
    const float eff = disarmed ? 0.0f : o.effort; Q.Step(eff, dt); t2 += dt;
    std::printf("stall,%.3f,%.3f,%.4f,%.4f,%d\n", t2, 10.0f, Q.ang / kDeg, eff, (int)disarmed);
  }
}
