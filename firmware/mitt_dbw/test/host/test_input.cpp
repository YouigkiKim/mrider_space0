// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Input judgement (04 §4): AngleCheck (§4.1), WheelSpeed (§7), IbusDecoder and RcInput (§4.2),
// EstopSense (§4.3). The Stage 0 cases of test_sensors.cpp that still apply are here, rewritten
// for the 04 rules (the range is now theta_R - 3 .. theta_L + 3 deg, the rate limit scales with
// dt, time is 64-bit, no c0 is "not calibrated"). CommandFreshness joins in stage 5.
//   ./test/host/run_host_tests.sh

#include <math.h>
#include <stdint.h>

#include <optional>

#include "check.h"
#include "config/mitt_config.h"
#include "core/calibration/steer_geometry.h"
#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/ibus_decoder.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/ibus_frames.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::config::kTickUs;
using mitt::core::AngleCheck;
using mitt::core::AngleOut;
using mitt::core::AngleSample;
using mitt::core::ComputeSteerGeometry;
using mitt::core::EstopOut;
using mitt::core::EstopPhase;
using mitt::core::EstopSense;
using mitt::core::I2cStatus;
using mitt::core::IbusDecoder;
using mitt::core::kRadPerDeg;
using mitt::core::LayerB;
using mitt::core::RcInput;
using mitt::core::RcOut;
using mitt::core::SwcPos;
using mitt::core::VehicleParams;
using mitt::core::WheelOut;
using mitt::core::WheelSpeed;
using mitt::test::Failed;
using mitt::test::Good;
using mitt::test::IbusBytes;
using mitt::test::IbusFrame;
using mitt::test::kC0;
using mitt::test::MakeIbusFrame;
using mitt::test::NoMagnet;
using mitt::test::RawForDeg;
using mitt::test::RcSticks;
using mitt::test::Vehicle2Like;

constexpr uint32_t kRecoverUs = mitt::config::kAngleRecoverMs * 1000u;

// An AngleCheck driven tick by tick, 4.8 ms apart unless told otherwise.
struct AngleRig {
  explicit AngleRig(std::optional<uint16_t> c0 = kC0, VehicleParams vehicle = Vehicle2Like(),
                    uint64_t start_us = 0)
      : v(vehicle), now_us(start_us) {
    check.Reset(ComputeSteerGeometry(v, c0), /*end_check_ok=*/false);
  }

  AngleOut Step(const AngleSample& s, uint32_t dt_us = kTickUs) {
    now_us += dt_us;
    return check.Update(s, now_us, dt_us);
  }

  uint16_t Raw(float deg) const { return RawForDeg(v, kC0, deg); }

  // Good samples at one angle for `us`; returns the last output.
  AngleOut Hold(float deg, uint32_t us) {
    AngleOut out;
    for (uint32_t t = 0; t < us; t += kTickUs) out = Step(Good(Raw(deg)));
    return out;
  }

  // Good samples moving from `from` to `to` in steps of `step_deg` per tick (continuous motion).
  AngleOut Move(float from, float to, float step_deg) {
    AngleOut out;
    const float dir = to > from ? 1.0f : -1.0f;
    for (float deg = from; dir * (to - deg) > 0.0f; deg += dir * step_deg)
      out = Step(Good(Raw(deg)));
    return Step(Good(Raw(to)));
  }

  VehicleParams v;
  AngleCheck check;
  uint64_t now_us;
};

bool Near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

// One count of the fixture's k, in rad: the resolution of every angle below.
constexpr float kCountRad = 360.0f / 4096.0f * kRadPerDeg;

// ---- AngleCheck -------------------------------------------------------------------------------

void test_angle_is_not_trusted_at_boot() {
  AngleRig rig;
  const AngleOut out = rig.Step(Good(kC0));
  CHECK(!out.ok);
  CHECK(Near(out.angle_rad, 0.0f, 1e-6f));  // the live value is shown all the same (04 §9.4)
}

void test_angle_is_trusted_after_200_ms_of_good_samples() {
  AngleRig rig;
  const uint64_t first_us = rig.now_us + kTickUs;
  uint64_t ok_at_us = 0;
  for (int i = 0; i < 100 && ok_at_us == 0; ++i) {
    if (rig.Step(Good(kC0)).ok) ok_at_us = rig.now_us;
  }
  CHECK(ok_at_us != 0);
  CHECK(ok_at_us - first_us >= kRecoverUs);           // not before 200 ms
  CHECK(ok_at_us - first_us < kRecoverUs + kTickUs);  // on the first tick after
}

void test_failed_read_faults_at_once_and_shows_the_last_good_angle() {
  AngleRig rig;
  CHECK(rig.Hold(5.0f, kRecoverUs + kTickUs).ok);
  for (I2cStatus st : {I2cStatus::kNak, I2cStatus::kShort, I2cStatus::kBusStuck}) {
    AngleRig r;
    r.Hold(5.0f, kRecoverUs + kTickUs);
    const AngleOut out = r.Step(Failed(st));
    CHECK(!out.ok);
    CHECK(Near(out.angle_rad, 5.0f * kRadPerDeg, kCountRad));
  }
}

void test_lost_magnet_faults_at_once_and_shows_the_last_good_angle() {
  AngleRig rig;
  CHECK(rig.Hold(-4.0f, kRecoverUs + kTickUs).ok);
  const AngleOut out = rig.Step(NoMagnet(rig.Raw(12.0f)));  // the raw value is noise now
  CHECK(!out.ok);
  CHECK(Near(out.angle_rad, -4.0f * kRadPerDeg, kCountRad));
}

void test_one_bad_sample_restarts_the_200_ms() {
  AngleRig rig;
  CHECK(rig.Hold(0.0f, kRecoverUs + kTickUs).ok);
  CHECK(!rig.Step(Failed(I2cStatus::kShort)).ok);
  CHECK(!rig.Hold(0.0f, kRecoverUs - kTickUs).ok);  // a whole new 200 ms is needed
  CHECK(rig.Hold(0.0f, 2 * kTickUs).ok);
}

void test_range_is_theta_R_minus_3_to_theta_L_plus_3_deg() {
  const auto g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  struct Case {
    float deg;
    bool in_range;
  };
  const Case cases[] = {
      {g.theta_left_deg + 2.8f, true},
      {g.theta_left_deg + 3.2f, false},
      {g.theta_right_deg - 2.8f, true},
      {g.theta_right_deg - 3.2f, false},
      {22.0f, false},  // inside the +-22.5 deg contract, but beyond this car's left end
  };
  for (const Case& c : cases) {
    AngleRig rig;
    CHECK(rig.Hold(c.deg, kRecoverUs + kTickUs).ok == c.in_range);
  }
}

void test_rate_limit_is_600_deg_per_s_times_the_real_dt() {
  // 600 deg/s x 4.8 ms = 2.88 deg per normal tick.
  AngleRig rig;
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  CHECK(rig.Step(Good(rig.Raw(2.5f))).ok);
  CHECK(!rig.Step(Good(rig.Raw(6.0f))).ok);  // +3.5 deg in 4.8 ms
  // A late tick may move further: 600 deg/s x 10 ms = 6 deg.
  AngleRig late;
  late.Hold(0.0f, kRecoverUs + kTickUs);
  CHECK(late.Step(Good(late.Raw(3.5f)), 10000).ok);
}

void test_stuck_bus_rests_reads_for_100_ms_after_the_read() {
  AngleRig rig;
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  const uint32_t took_us = 66000;  // stock Wire: 16 ms bus wait + 50 ms transfer timeout
  rig.Step(Failed(I2cStatus::kBusStuck, took_us));
  const uint64_t stuck_at = rig.now_us;
  const uint64_t rest_end = stuck_at + took_us + mitt::config::kAngleBusRestMs * 1000u;
  CHECK(!rig.check.ReadAllowed(stuck_at + kTickUs));
  CHECK(!rig.check.ReadAllowed(rest_end - 1));
  CHECK(rig.check.ReadAllowed(rest_end));
  // While resting the tick passes Skipped(): still bad, nothing restarts the rest.
  CHECK(!rig.Step(AngleSample::Skipped()).ok);
  CHECK(!rig.check.ReadAllowed(rig.now_us));
}

void test_short_failures_do_not_rest_reads() {
  AngleRig rig;
  rig.Step(Failed(I2cStatus::kNak));
  CHECK(rig.check.ReadAllowed(rig.now_us + kTickUs));
  rig.Step(Failed(I2cStatus::kShort));
  CHECK(rig.check.ReadAllowed(rig.now_us + kTickUs));
}

void test_no_c0_is_not_calibrated() {
  AngleRig rig(std::nullopt);
  const AngleOut out = rig.Hold(0.0f, 1000000);
  CHECK(!out.ok);
  CHECK(out.angle_rad == 0.0f);  // no c0, no angle: 0 (04 §9.4)
}

void test_centre_outside_the_travel_is_not_calibrated() {
  // A c0 beyond the left end: theta_L = k (c_L - c0) < 0. Never trusted, angle still shown.
  const uint16_t c0 = 2400;
  AngleRig rig(c0);
  AngleOut out;
  for (int i = 0; i < 300; ++i) out = rig.Step(Good(c0 + 20));
  CHECK(!out.ok);
  CHECK(Near(out.angle_rad, 20 * kCountRad, kCountRad / 2));
}

void test_live_angle_is_shown_even_when_a_check_fails() {
  AngleRig rig;
  const auto g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  const float beyond = g.theta_left_deg + 5.0f;
  const AngleOut out = rig.Step(Good(rig.Raw(beyond)));
  CHECK(!out.ok);
  CHECK(Near(out.angle_rad, beyond * kRadPerDeg, kCountRad));
}

void test_rate_jump_that_stays_latches_the_reference() {
  AngleRig rig;
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  rig.Step(Good(rig.Raw(5.0f)));  // the magnet cap slipped 5 deg in one tick
  const AngleOut out = rig.Hold(5.0f, 2 * kRecoverUs);
  CHECK(!out.ok);
  CHECK(rig.check.reference_latched());
}

// AngleOut::value_fault: a magnet, range or rate fault in this sample (ZeroGate starts its end
// check over at it, 04 §4.1, §9.2). Not a failed or skipped read (04 §12 X24), a missing c0 or a
// good sample.
void test_value_fault_marks_magnet_range_and_rate_faults_only() {
  AngleRig rig;
  CHECK(!rig.Hold(0.0f, kRecoverUs + kTickUs).value_fault);
  CHECK(rig.Step(NoMagnet(rig.Raw(0.0f))).value_fault);  // magnet
  CHECK(!rig.Step(Good(rig.Raw(0.0f))).value_fault);     // a reading again, after the gap
  CHECK(rig.Step(Good(rig.Raw(5.0f))).value_fault);      // rate: 5 deg in one tick
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  const auto g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  CHECK(!rig.Move(0.0f, g.theta_left_deg + 2.0f, 1.0f).value_fault);  // in range (theta_L + 3)
  CHECK(rig.Move(g.theta_left_deg + 2.0f, g.theta_left_deg + 5.0f, 1.0f).value_fault);  // range
  for (I2cStatus st : {I2cStatus::kNak, I2cStatus::kShort, I2cStatus::kBusStuck}) {
    AngleRig r;
    r.Hold(0.0f, kRecoverUs + kTickUs);
    CHECK(!r.Step(Failed(st)).value_fault);
  }
  CHECK(!rig.Step(AngleSample::Skipped()).value_fault);
  AngleRig no_c0(std::nullopt);
  CHECK(!no_c0.Step(Good(kC0)).value_fault);
}

void test_continuous_motion_through_a_range_fault_does_not_latch() {
  // The reference follows motion within the rate limit, also while out of range.
  AngleRig rig;
  const auto g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  rig.Hold(g.theta_left_deg - 1.0f, kRecoverUs + kTickUs);
  rig.Move(g.theta_left_deg - 1.0f, g.theta_left_deg + 5.0f, 1.0f);  // out of range
  CHECK(!rig.check.ok());
  rig.Move(g.theta_left_deg + 5.0f, 0.0f, 1.0f);  // back, and on to the centre
  const AngleOut out = rig.Hold(0.0f, kRecoverUs + kTickUs);
  CHECK(out.ok);
  CHECK(!rig.check.reference_latched());
}

void test_magnet_fault_with_the_angle_back_in_place_recovers() {
  AngleRig rig;
  rig.Hold(2.0f, kRecoverUs + kTickUs);
  for (int i = 0; i < 5; ++i) rig.Step(NoMagnet(static_cast<uint16_t>(997 * i)));  // noise
  const AngleOut out = rig.Hold(2.0f, kRecoverUs + kTickUs);
  CHECK(out.ok);
  CHECK(!rig.check.reference_latched());
}

void test_magnet_fault_with_the_angle_moved_latches() {
  // Values across a magnet fault are never bridged: a change there may be the cap turning.
  AngleRig rig;
  rig.Hold(2.0f, kRecoverUs + kTickUs);
  for (int i = 0; i < 5; ++i) rig.Step(NoMagnet(rig.Raw(2.0f)));
  const AngleOut out = rig.Hold(3.5f, kRecoverUs + kTickUs);  // 1.5 deg > 1 deg
  CHECK(!out.ok);
  CHECK(rig.check.reference_latched());
}

void test_small_change_across_a_magnet_fault_is_accepted() {
  AngleRig rig;
  rig.Hold(2.0f, kRecoverUs + kTickUs);
  rig.Step(NoMagnet(rig.Raw(2.0f)));
  CHECK(rig.Hold(2.8f, kRecoverUs + kTickUs).ok);  // 0.8 deg <= 1 deg
}

void test_failed_reads_only_are_not_compared() {
  // 04 §12 X24: no value was read, so nothing to compare; good values for 200 ms recover.
  AngleRig rig;
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  for (int i = 0; i < 10; ++i) rig.Step(Failed(I2cStatus::kNak));
  const AngleOut out = rig.Hold(6.0f, kRecoverUs + kTickUs);
  CHECK(out.ok);
  CHECK(!rig.check.reference_latched());
}

void test_value_fault_before_any_good_value_is_not_compared() {
  // A magnet fault right after boot: no good value yet, so no reference to compare with and no
  // episode (04 §4.1, core/input/angle_check.h). Good values for 200 ms recover, unlatched.
  AngleRig rig;
  for (int i = 0; i < 5; ++i) rig.Step(NoMagnet(static_cast<uint16_t>(997 * i)));  // noise
  const AngleOut out = rig.Hold(0.0f, kRecoverUs + kTickUs);
  CHECK(out.ok);
  CHECK(!rig.check.reference_latched());
}

void test_only_an_end_check_zero_clears_the_latch() {
  AngleRig rig;
  rig.Hold(0.0f, kRecoverUs + kTickUs);
  rig.Step(Good(rig.Raw(5.0f)));
  rig.Hold(5.0f, kRecoverUs + kTickUs);
  CHECK(rig.check.reference_latched());
  // A zero without the end check does not clear it (04 §4.1, §9.2).
  rig.check.Reset(ComputeSteerGeometry(rig.v, rig.Raw(5.0f)), /*end_check_ok=*/false);
  CHECK(!rig.Hold(5.0f, 3 * kRecoverUs).ok);
  CHECK(rig.check.reference_latched());
  // A zero that passed the end check does, and the 200 ms run from there.
  rig.check.Reset(ComputeSteerGeometry(rig.v, rig.Raw(5.0f)), /*end_check_ok=*/true);
  CHECK(!rig.check.reference_latched());
  CHECK(!rig.Hold(5.0f, kRecoverUs - kTickUs).ok);
  CHECK(rig.Hold(5.0f, 2 * kTickUs).ok);
}

void test_a_zero_restarts_the_200_ms() {
  AngleRig rig;
  CHECK(rig.Hold(1.0f, kRecoverUs + kTickUs).ok);
  rig.check.Reset(ComputeSteerGeometry(rig.v, rig.Raw(1.0f)), /*end_check_ok=*/false);
  CHECK(!rig.check.ok());
  CHECK(!rig.Hold(1.0f, kRecoverUs - kTickUs).ok);
  const AngleOut out = rig.Hold(1.0f, 2 * kTickUs);
  CHECK(out.ok);
  CHECK(Near(out.angle_rad, 0.0f, 1e-6f));  // the new zero
}

void test_angle_wraps_across_the_raw_seam() {
  // c0 near 0: raw 4090 is 16 counts right of it, not 4080 counts left.
  const uint16_t c0 = 10;
  VehicleParams v = Vehicle2Like();
  v.raw_left = c0 + 177;
  v.raw_right = static_cast<uint16_t>(4096 + c0 - 233);
  AngleRig rig(c0, v);
  AngleOut out;
  for (int i = 0; i < 50; ++i) out = rig.Step(Good(4090));
  CHECK(out.ok);
  CHECK(Near(out.angle_rad, -16 * kCountRad, kCountRad / 2));
}

void test_trust_survives_the_32_bit_micros_wrap() {
  AngleRig rig(kC0, Vehicle2Like(), (uint64_t{1} << 32) - 100000);  // 100 ms before the wrap
  CHECK(rig.Hold(0.0f, kRecoverUs + kTickUs).ok);
  CHECK(rig.now_us > (uint64_t{1} << 32));
  CHECK(rig.Hold(0.0f, kRecoverUs).ok);
}

void test_negative_k_still_reads_left_as_positive() {
  AngleRig rig(kC0, mitt::test::NegativeK());
  const auto g = ComputeSteerGeometry(rig.v, kC0);
  CHECK(g.valid);
  const AngleOut out = rig.Hold(10.0f, kRecoverUs + kTickUs);
  CHECK(out.ok);
  CHECK(Near(out.angle_rad, 10.0f * kRadPerDeg, kCountRad));
}

// ---- WheelSpeed -------------------------------------------------------------------------------

constexpr float kMetersPerTick = 0.643f / 36.0f;
constexpr float kOneTickSpeed = kMetersPerTick / 0.2f;  // ~0.089 m/s: one tick per window

// Runs a WheelSpeed for `ms` at 4.8 ms ticks with the count `ticks_at(t_s)`.
template <typename F>
WheelOut Run(WheelSpeed& wheel, uint64_t& now_us, uint32_t ms, F ticks_at) {
  WheelOut out;
  for (uint32_t t = 0; t < ms * 1000u; t += kTickUs) {
    now_us += kTickUs;
    out = wheel.Update(ticks_at(static_cast<double>(now_us) * 1e-6), now_us);
  }
  return out;
}

void test_one_wheel_rev_per_second_is_one_circumference_per_second() {
  WheelSpeed wheel(kMetersPerTick, 1);
  uint64_t now = 0;
  const WheelOut out = Run(wheel, now, 1000, [](double s) { return int32_t(floor(36.0 * s)); });
  CHECK(Near(out.speed_mps, 0.643f, kOneTickSpeed));  // within one tick per window (04 §7)
  CHECK(!out.stopped);
  CHECK(out.drive_ticks == int32_t(floor(36.0 * static_cast<double>(now) * 1e-6)));
}

void test_drive_ticks_sign_applies_to_count_and_speed() {
  WheelSpeed wheel(kMetersPerTick, -1);
  uint64_t now = 0;
  const WheelOut out = Run(wheel, now, 1000, [](double s) { return int32_t(floor(36.0 * s)); });
  CHECK(out.drive_ticks < 0);
  CHECK(Near(out.speed_mps, -0.643f, kOneTickSpeed));
}

void test_still_wheel_is_zero_and_stopped() {
  WheelSpeed wheel(kMetersPerTick, 1);
  uint64_t now = 0;
  const WheelOut out = Run(wheel, now, 500, [](double) { return int32_t{1234}; });
  CHECK(out.speed_mps == 0.0f);
  CHECK(out.net_ticks == 0);
  CHECK(out.stopped);
  CHECK(out.drive_ticks == 1234);
}

void test_stuck_channel_flicker_is_no_motion() {
  // One channel stuck: the other one's edges count +1, -1, +1 ... (04 §7). The edges follow the
  // wheel rocking on a magnet boundary, not the tick: a toggle on every tick has the same parity
  // 42 samples apart and never makes a net of +-1. So toggle on irregular ticks, check every tick.
  WheelSpeed wheel(kMetersPerTick, 1);
  uint64_t now = 0;
  uint32_t lcg = 12345u;
  int32_t level = 0;
  int net_one_ticks = 0;
  for (int i = 0; i < 2000; ++i) {
    now += kTickUs;
    lcg = lcg * 1103515245u + 12345u;
    if ((lcg >> 16) % 3u == 0u) level ^= 1;  // an edge on about one tick in three
    const WheelOut out = wheel.Update(level, now);
    CHECK(out.stopped);
    // The speed bound needs a full window: until then the span is shorter than 200 ms.
    if (now <= uint64_t{mitt::config::kDriveWindowMs} * 1000u + kTickUs) continue;
    if (out.net_ticks != 0) ++net_one_ticks;
    CHECK(fabsf(out.speed_mps) <= kOneTickSpeed);
  }
  CHECK(net_one_ticks > 0);  // a net of +-1 did happen
}

void test_net_motion_of_one_tick_is_stopped_two_is_not() {
  // 04 §7: stopped = net motion <= 1 tick (kDriveStillTicks) in the 200 ms window.
  const int32_t still = mitt::config::kDriveStillTicks;
  const int32_t steps[] = {still, -still, still + 1, -(still + 1)};
  for (int32_t step : steps) {
    WheelSpeed wheel(kMetersPerTick, 1);
    uint64_t now = 0;
    Run(wheel, now, 300, [](double) { return int32_t{100}; });
    now += kTickUs;
    const WheelOut out = wheel.Update(100 + step, now);
    CHECK(out.net_ticks == step);
    CHECK(out.stopped == (step == still || step == -still));
  }
}

void test_count_wrap_keeps_the_speed() {
  WheelSpeed wheel(kMetersPerTick, 1);
  uint64_t now = 0;
  // 36 ticks/s starting 10 ticks below INT32_MAX: the hardware counter wraps after ~0.3 s.
  const auto ticks = [](double s) {
    return static_cast<int32_t>(static_cast<uint32_t>(INT32_MAX - 10) +
                                static_cast<uint32_t>(floor(36.0 * s)));
  };
  const WheelOut out = Run(wheel, now, 1000, ticks);
  CHECK(Near(out.speed_mps, 0.643f, kOneTickSpeed));
  CHECK(out.drive_ticks < 0);  // wrapped, like the int32 message field
}

void test_speed_returns_to_zero_one_window_after_stopping() {
  WheelSpeed wheel(kMetersPerTick, 1);
  uint64_t now = 0;
  Run(wheel, now, 1000, [](double s) { return int32_t(floor(36.0 * s)); });
  const int32_t held = int32_t(floor(36.0 * static_cast<double>(now) * 1e-6));
  WheelOut out = Run(wheel, now, 100, [held](double) { return held; });
  CHECK(!out.stopped);  // half a window: the motion is still in it
  out = Run(wheel, now, 110, [held](double) { return held; });
  CHECK(out.speed_mps == 0.0f);
  CHECK(out.stopped);
}

void test_window_is_at_least_200_ms_with_late_ticks() {
  // Ticks 50 ms apart (the dt clamp limit): the window reaches back to the sample >= 200 ms old.
  WheelSpeed wheel(kMetersPerTick, 1);
  WheelOut out;
  for (int i = 0; i <= 10; ++i) out = wheel.Update(10 * i, 50000u * static_cast<uint64_t>(i));
  CHECK(out.net_ticks == 40);  // 200 ms back: 4 samples of 10 ticks
  CHECK(Near(out.speed_mps, 40 * kMetersPerTick / 0.2f, 1e-4f));
}

void test_first_samples_use_the_time_since_boot() {
  WheelSpeed wheel(kMetersPerTick, 1);
  WheelOut out = wheel.Update(5, 1000);
  CHECK(out.speed_mps == 0.0f);  // one sample: no time span yet
  out = wheel.Update(7, 1000 + kTickUs);
  CHECK(out.net_ticks == 2);
  CHECK(Near(out.speed_mps, 2 * kMetersPerTick / (kTickUs * 1e-6f), 1e-3f));
}

// ---- IbusDecoder ------------------------------------------------------------------------------
// The first three cases are TestIbus of firmware/bench/test/test_drive_mode_demo.cpp (branch
// origin/firmware/closedloop, commit 1255b270c0d8, Jeong-dahun), ported with fixed arrays.

// Channel words 1000, 1050, ... with CH5 = 2000, as in TestIbus.
void FillTestChannels(uint16_t (&ch)[mitt::test::kIbusChannels]) {
  for (size_t c = 0; c < mitt::test::kIbusChannels; ++c)
    ch[c] = static_cast<uint16_t>(1000 + 50 * c);
  ch[4] = 2000;
}

int FeedAll(IbusDecoder& d, const uint8_t* bytes, size_t n) {
  int good = 0;
  for (size_t i = 0; i < n; ++i) good += d.Feed(bytes[i]) ? 1 : 0;
  return good;
}

void test_ibus_resyncs_on_the_header_after_junk() {
  IbusDecoder d;
  const uint8_t junk[] = {0x00, 0x40, 0x20, 0x13, 0x55, 0x20};
  uint16_t ch[mitt::test::kIbusChannels];
  FillTestChannels(ch);
  const IbusFrame f = MakeIbusFrame(ch);
  int good = FeedAll(d, junk, sizeof(junk));
  good += FeedAll(d, f.bytes, sizeof(f.bytes));
  CHECK(good == 1);
  CHECK(d.good_frames() == 1);
  CHECK(d.bad_frames() == 0);
  for (uint8_t c = 1; c <= 14; ++c) CHECK(d.channel(c) == ch[c - 1]);
}

void test_ibus_bad_checksum_is_counted_and_keeps_the_last_channels() {
  IbusDecoder d;
  uint16_t ch[mitt::test::kIbusChannels];
  FillTestChannels(ch);
  const IbusFrame good = MakeIbusFrame(ch);
  FeedAll(d, good.bytes, sizeof(good.bytes));
  uint16_t other[mitt::test::kIbusChannels];
  for (uint16_t& v : other) v = 1500;
  IbusFrame bad = MakeIbusFrame(other);
  bad.bytes[10] ^= 0x01;  // one bit of a channel byte
  CHECK(FeedAll(d, bad.bytes, sizeof(bad.bytes)) == 0);
  CHECK(d.bad_frames() == 1);
  CHECK(d.good_frames() == 1);
  for (uint8_t c = 1; c <= 14; ++c) CHECK(d.channel(c) == ch[c - 1]);
}

void test_ibus_fresh_decoder_has_no_channels() {
  const IbusDecoder d;
  for (uint8_t c = 1; c <= 14; ++c) CHECK(d.channel(c) == 0);
  CHECK(d.channel(0) == 0);  // no CH0 or CH15: 0 fails every range check
  CHECK(d.channel(15) == 0);
}

void test_ibus_checksum_is_0xffff_minus_the_sum_of_30_bytes() {
  uint8_t frame[32] = {0x20, 0x40};  // all channels 0
  CHECK(mitt::core::IbusChecksum(frame) == 0xFFFF - 0x60);
  uint16_t ch[mitt::test::kIbusChannels];
  FillTestChannels(ch);
  const IbusFrame f = MakeIbusFrame(ch);  // the generator's own checksum code
  CHECK(mitt::core::IbusChecksum(f.bytes) == static_cast<uint16_t>(f.bytes[30] | f.bytes[31] << 8));
}

void test_ibus_frame_split_across_ticks_is_decoded() {
  IbusDecoder d;
  const IbusFrame f = MakeIbusFrame(RcSticks{});
  CHECK(FeedAll(d, f.bytes, 13) == 0);
  CHECK(FeedAll(d, f.bytes + 13, sizeof(f.bytes) - 13) == 1);
  CHECK(d.channel(6) == mitt::test::kSwcKillUs);
}

void test_ibus_reset_drops_a_partial_frame() {
  RcSticks a;
  a.steer_us = 1100;
  RcSticks b;
  b.steer_us = 1900;
  const IbusFrame fa = MakeIbusFrame(a);
  const IbusFrame fb = MakeIbusFrame(b);
  // Without Reset(): the tail of the partial frame is taken from the next one -> bad.
  IbusDecoder kept;
  FeedAll(kept, fa.bytes, 20);
  CHECK(FeedAll(kept, fb.bytes, sizeof(fb.bytes)) == 0);
  CHECK(kept.bad_frames() == 1);
  // With Reset(): the next frame is assembled from its own bytes only.
  IbusDecoder reset;
  FeedAll(reset, fa.bytes, 20);
  reset.Reset();
  CHECK(FeedAll(reset, fb.bytes, sizeof(fb.bytes)) == 1);
  CHECK(reset.bad_frames() == 0);
  CHECK(reset.channel(1) == 1900);
}

void test_ibus_channel_value_is_the_low_12_bits_of_the_word() {
  // As dmd::Ibus and bench ibus_monitor (& 0x0FFF): a receiver with more than 14 channels uses
  // the top nibbles for the extra ones, and the checksum still covers the whole word.
  uint16_t ch[mitt::test::kIbusChannels];
  for (uint16_t& v : ch) v = 1500;
  ch[0] = 0x1000 | 1500;
  ch[5] = 0xF000 | 1000;
  IbusDecoder d;
  const IbusFrame f = MakeIbusFrame(ch);
  CHECK(FeedAll(d, f.bytes, sizeof(f.bytes)) == 1);
  CHECK(d.channel(1) == 1500);
  CHECK(d.channel(6) == 1000);
  CHECK(d.channel(2) == 1500);
}

// ---- RcInput ----------------------------------------------------------------------------------

// An RcInput fed as DbwLogic feeds it: a tick every 4.8 ms with the frames sent since the last
// one, the transmitter sending `sticks` every 7.7 ms while tx_on.
struct RcRig {
  RcOut Tick(uint32_t dt_us = kTickUs) {
    now_us += dt_us;
    bytes.Clear();
    while (next_frame_us <= now_us) {
      if (tx_on) bytes.Add(MakeIbusFrame(sticks));
      next_frame_us += mitt::test::kIbusFramePeriodUs;
    }
    if (bytes.size > 0) last_rx_us = now_us;
    out = rc.Update(bytes.Span(), now_us);
    return out;
  }
  // One tick with exactly these frames (no schedule).
  RcOut TickWith(const RcSticks* frames, size_t n, uint32_t dt_us = kTickUs) {
    now_us += dt_us;
    next_frame_us = now_us + mitt::test::kIbusFramePeriodUs;
    bytes.Clear();
    for (size_t i = 0; i < n; ++i) bytes.Add(MakeIbusFrame(frames[i]));
    out = rc.Update(bytes.Span(), now_us);
    return out;
  }
  RcOut Run(uint32_t ms) {
    const uint64_t end = now_us + uint64_t{ms} * 1000u;
    while (now_us < end) Tick();
    return out;
  }
  // Ticks for `ms`, counting the ticks that showed an arm or autonomous edge.
  void Count(uint32_t ms, int& arm_edges, int& auto_edges) {
    const uint64_t end = now_us + uint64_t{ms} * 1000u;
    while (now_us < end) {
      Tick();
      arm_edges += out.arm_edge ? 1 : 0;
      auto_edges += out.auto_edge ? 1 : 0;
    }
  }

  RcInput rc;
  uint64_t now_us = 0;
  uint64_t last_rx_us = 0;  // the last tick that received frames
  uint64_t next_frame_us = 0;
  bool tx_on = true;
  RcSticks sticks;
  IbusBytes bytes;
  RcOut out;
};

void test_rc_is_lost_until_the_first_valid_frame() {
  RcRig rig;
  rig.tx_on = false;
  RcOut out = rig.Run(50);
  CHECK(!out.ok);
  CHECK(out.lost);  // FAULT_RC_LOSS from boot until the first frame
  CHECK(out.swc == SwcPos::kUnknown);
  CHECK(out.layer_b == LayerB::kUnknown);
  CHECK(!out.sticks_centered);
  rig.tx_on = true;
  out = rig.Run(20);
  CHECK(out.ok);
  CHECK(!out.lost);
  CHECK(out.swc == SwcPos::kKill);
  CHECK(out.layer_b == LayerB::kOff);
  CHECK(out.sticks_centered);
}

void test_rc_is_lost_100_ms_after_the_last_valid_frame() {
  RcRig rig;
  rig.Run(200);
  rig.tx_on = false;
  while (rig.Tick().ok) {
  }
  const uint64_t age = rig.now_us - rig.last_rx_us;
  CHECK(age >= 100000u);  // lost at 100 ms, not before
  CHECK(age < 100000u + kTickUs);
  CHECK(rig.out.lost);
  CHECK(rig.out.swc == SwcPos::kUnknown);  // forgotten
  CHECK(!rig.out.sticks_centered);
  CHECK(!rig.out.arm_edge);
}

void test_rc_is_lost_at_exactly_100_ms_the_stopped_side() {
  // 04 says "more than 100 ms"; at exactly 100 ms the RC is already lost (rc_input.h).
  RcRig rig;
  const RcSticks kill;
  const RcSticks two[] = {kill, kill};
  CHECK(rig.TickWith(two, 2).ok);
  RcOut out = rig.TickWith(nullptr, 0, 99999);
  CHECK(out.ok);
  CHECK(!out.lost);
  out = rig.TickWith(nullptr, 0, 1);
  CHECK(!out.ok);
  CHECK(out.lost);
}

void test_used_channel_outside_900_2100_us_is_a_bad_frame() {
  const uint16_t bad_values[] = {899, 2101, 0, 0x4000 | 2500};
  for (int ch = 0; ch < 4; ++ch) {
    for (uint16_t v : bad_values) {
      RcRig rig;
      if (ch == 0) rig.sticks.steer_us = v;
      if (ch == 1) rig.sticks.throttle_us = v;
      if (ch == 2) rig.sticks.swa_us = v;
      if (ch == 3) rig.sticks.swc_us = v;
      const RcOut out = rig.Run(50);
      CHECK(!out.ok);
      CHECK(rig.rc.valid_frames() == 0);
      CHECK(rig.rc.bad_frames() > 0);
    }
  }
  // 900 and 2100 are inside; an unused channel (CH3) is not checked.
  uint16_t ch[mitt::test::kIbusChannels];
  for (uint16_t& v : ch) v = 1500;
  ch[0] = 900;
  ch[1] = 2100;
  ch[2] = 0;
  ch[4] = 900;
  ch[5] = 2100;
  RcInput rc;
  IbusBytes bytes;
  bytes.Add(MakeIbusFrame(ch));
  const RcOut out = rc.Update(bytes.Span(), 1000);
  CHECK(out.ok);
  CHECK(rc.valid_frames() == 1);
}

void test_bad_frames_do_not_hold_off_rc_loss() {
  RcRig rig;
  rig.Run(100);
  rig.sticks.steer_us = 2500;  // every frame now bad
  rig.Run(95);
  CHECK(rig.out.ok);  // the last valid frame is < 100 ms old
  rig.Run(15);
  CHECK(!rig.out.ok);
  CHECK(rig.out.lost);
}

// RcOut::kill_frame (the Supervisor's "KILL seen after RELEASED", 04 §5.1): a valid frame came
// this tick, the last one shows KILL, and KILL is confirmed. Old evidence does not count.
void test_kill_frame_is_a_valid_kill_frame_of_this_tick_with_kill_confirmed() {
  RcRig rig;
  RcSticks kill;
  RcSticks manual;
  manual.swc_us = mitt::test::kSwcManualUs;
  CHECK(!rig.TickWith(&kill, 1).kill_frame);  // KILL not confirmed yet
  CHECK(rig.TickWith(&kill, 1).kill_frame);
  CHECK(!rig.TickWith(&kill, 0).kill_frame);    // no frame this tick
  CHECK(!rig.TickWith(&manual, 1).kill_frame);  // the last frame shows MANUAL (KILL confirmed)
  CHECK(rig.out.swc == SwcPos::kKill);
  const RcSticks kill_then_manual[] = {kill, manual};
  CHECK(!rig.TickWith(kill_then_manual, 2).kill_frame);
  RcSticks bad = kill;
  bad.steer_us = 2500;  // a bad frame (out of range) shows nothing
  CHECK(!rig.TickWith(&bad, 1).kill_frame);
}

// RcOut::zero_risk_frame (EstopSense Z1 condition 2, 04 §4.3): any valid frame of the tick with
// Layer B on, as judged up to that frame, and CH1 or CH2 outside the deadband; not only the last.
void test_zero_risk_frame_is_any_frame_with_layer_b_on_and_a_stick_off_centre() {
  RcRig rig;
  RcSticks centred;
  centred.swa_us = mitt::test::kSwaOnUs;
  RcSticks steered = centred;
  steered.steer_us = 1700;
  RcSticks throttled = centred;
  throttled.throttle_us = 1300;
  const RcSticks burst[] = {steered, centred};  // a late tick: the last frame is centred again
  const RcOut out = rig.TickWith(burst, 2);
  CHECK(out.layer_b == LayerB::kOn);
  CHECK(out.sticks_centered);
  CHECK(out.zero_risk_frame);
  const RcSticks burst2[] = {centred, throttled, centred};
  CHECK(rig.TickWith(burst2, 3).zero_risk_frame);
  CHECK(!rig.TickWith(&centred, 1).zero_risk_frame);
  CHECK(!rig.TickWith(&centred, 0).zero_risk_frame);  // no frame this tick

  RcRig off;  // Layer B off in that frame: no risk, even if Layer B is on by the tick's end
  RcSticks off_steered = steered;
  off_steered.swa_us = mitt::test::kSwaOffUs;
  const RcSticks then_on[] = {off_steered, centred};
  const RcOut o = off.TickWith(then_on, 2);
  CHECK(o.layer_b == LayerB::kOn);
  CHECK(!o.zero_risk_frame);
  RcSticks bad = steered;
  bad.throttle_us = 2500;  // a bad frame (out of range) shows nothing
  CHECK(!off.TickWith(&bad, 1).zero_risk_frame);
}

void test_swc_is_confirmed_by_2_frames_in_a_row() {
  RcRig rig;
  RcSticks kill;
  RcOut out = rig.TickWith(&kill, 1);
  CHECK(out.ok);
  CHECK(out.swc == SwcPos::kUnknown);  // one frame
  out = rig.TickWith(&kill, 1);
  CHECK(out.swc == SwcPos::kKill);
}

void test_swc_thresholds_are_those_of_bench_ibus_monitor() {
  struct Case {
    uint16_t us;
    SwcPos pos;
  };
  const Case cases[] = {{900, SwcPos::kKill},    {1249, SwcPos::kKill},   {1250, SwcPos::kManual},
                        {1500, SwcPos::kManual}, {1750, SwcPos::kManual}, {1751, SwcPos::kAuto},
                        {2100, SwcPos::kAuto}};
  for (const Case& c : cases) {
    RcRig rig;
    rig.sticks.swc_us = c.us;
    CHECK(rig.Run(30).swc == c.pos);
  }
}

void test_one_frame_flicker_does_not_change_swc() {
  RcRig rig;
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Run(50);
  RcSticks manual = rig.sticks;
  RcSticks kill = rig.sticks;
  kill.swc_us = mitt::test::kSwcKillUs;
  const RcSticks flicker[] = {manual, kill, manual, manual};
  const RcOut out = rig.TickWith(flicker, 4);
  CHECK(out.swc == SwcPos::kManual);
  CHECK(!out.arm_edge);
}

void test_kill_to_manual_is_one_arm_request() {
  RcRig rig;
  rig.Run(50);  // KILL confirmed
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  int arm = 0;
  int autonomous = 0;
  rig.Count(200, arm, autonomous);
  CHECK(arm == 1);
  CHECK(autonomous == 0);
  CHECK(rig.out.swc == SwcPos::kManual);
}

void test_manual_at_boot_is_no_arm_request() {
  RcRig rig;
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  int arm = 0;
  int autonomous = 0;
  rig.Count(500, arm, autonomous);
  CHECK(arm == 0);
  CHECK(rig.out.swc == SwcPos::kManual);
}

void test_rc_loss_forgets_swc_so_kill_is_needed_again() {
  RcRig rig;
  rig.Run(50);
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Run(50);
  rig.tx_on = false;  // the transmitter goes off
  rig.Run(150);
  rig.tx_on = true;  // ... and comes back still in MANUAL: no arm request
  int arm = 0;
  int autonomous = 0;
  rig.Count(300, arm, autonomous);
  CHECK(arm == 0);
  rig.sticks.swc_us = mitt::test::kSwcKillUs;  // KILL, then MANUAL: the explicit re-arm
  rig.Count(50, arm, autonomous);
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Count(50, arm, autonomous);
  CHECK(arm == 1);
}

void test_a_gap_that_no_tick_saw_still_forgets_swc() {
  RcRig rig;
  rig.Run(50);  // KILL confirmed
  RcSticks manual;
  manual.swc_us = mitt::test::kSwcManualUs;
  const RcSticks two[] = {manual, manual};
  const RcOut out = rig.TickWith(two, 2, 120000);  // one late tick, 120 ms after the last frame
  CHECK(out.ok);
  CHECK(out.swc == SwcPos::kManual);
  CHECK(!out.arm_edge);  // the KILL before the gap does not count
}

void test_manual_to_auto_is_an_autonomous_request() {
  RcRig rig;
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Run(50);
  rig.sticks.swc_us = mitt::test::kSwcAutoUs;
  int arm = 0;
  int autonomous = 0;
  rig.Count(100, arm, autonomous);
  CHECK(autonomous == 1);
  CHECK(arm == 0);
  // KILL -> AUTO directly is neither request
  RcRig skip;
  skip.Run(50);
  skip.sticks.swc_us = mitt::test::kSwcAutoUs;
  arm = autonomous = 0;
  skip.Count(100, arm, autonomous);
  CHECK(arm == 0);
  CHECK(autonomous == 0);
}

void test_edge_taken_back_in_the_same_tick_is_no_edge() {
  RcRig rig;
  rig.Run(50);  // KILL confirmed
  RcSticks manual;
  manual.swc_us = mitt::test::kSwcManualUs;
  const RcSticks kill;
  const RcSticks back[] = {manual, manual, kill, kill};
  const RcOut out = rig.TickWith(back, 4);
  CHECK(out.swc == SwcPos::kKill);
  CHECK(!out.arm_edge);
  const RcSticks forward[] = {manual, manual};
  CHECK(rig.TickWith(forward, 2).arm_edge);
}

void test_kill_confirmed_inside_one_tick_is_reported_even_if_taken_back() {
  RcRig rig;
  rig.Run(50);  // KILL confirmed
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Run(50);  // MANUAL confirmed: armed and driving
  const RcSticks manual = rig.sticks;
  RcSticks kill = rig.sticks;
  kill.swc_us = mitt::test::kSwcKillUs;
  // A late tick carries KILL, KILL, MANUAL, MANUAL: the KILL still reaches the Supervisor.
  const RcSticks blip[] = {kill, kill, manual, manual};
  RcOut out = rig.TickWith(blip, 4);
  CHECK(out.ok);
  CHECK(out.swc == SwcPos::kKill);
  CHECK(!out.arm_edge);
  CHECK(!out.auto_edge);
  // The MANUAL after it is no arm request, in this tick or the next ones.
  const RcSticks still_manual[] = {manual, manual};
  out = rig.TickWith(still_manual, 2);
  CHECK(out.swc == SwcPos::kManual);
  CHECK(!out.arm_edge);
  int arm = 0;
  int autonomous = 0;
  rig.Count(100, arm, autonomous);
  CHECK(arm == 0);
  // A new KILL -> MANUAL is.
  rig.sticks.swc_us = mitt::test::kSwcKillUs;
  rig.Count(50, arm, autonomous);
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Count(50, arm, autonomous);
  CHECK(arm == 1);
}

void test_sticks_are_centered_strictly_inside_the_5_percent_deadband() {
  struct Case {
    uint16_t steer;
    uint16_t throttle;
    bool centered;
  };
  const Case cases[] = {{1500, 1500, true},  {1524, 1476, true},  {1476, 1524, true},
                        {1525, 1500, false}, {1500, 1475, false}, {1600, 1500, false}};
  for (const Case& c : cases) {
    RcRig rig;
    rig.sticks.steer_us = c.steer;
    rig.sticks.throttle_us = c.throttle;
    CHECK(rig.Run(30).sticks_centered == c.centered);
  }
}

void test_override_is_a_stick_at_30_percent_or_more() {
  struct Case {
    uint16_t steer;
    uint16_t throttle;
    bool override_;
  };
  const Case cases[] = {{1649, 1500, false}, {1650, 1500, true}, {1351, 1500, false},
                        {1350, 1500, true},  {1500, 1650, true}, {1500, 1351, false}};
  for (const Case& c : cases) {
    RcRig rig;
    rig.sticks.steer_us = c.steer;
    rig.sticks.throttle_us = c.throttle;
    CHECK(rig.Run(30).stick_override == c.override_);
  }
}

void test_sticks_are_minus_1_to_plus_1_and_0_in_the_deadband() {
  struct Case {
    uint16_t us;
    float value;
  };
  const Case cases[] = {{2000, 1.0f}, {2100, 1.0f}, {1000, -1.0f}, {900, -1.0f},
                        {1520, 0.0f}, {1600, 0.2f}, {1250, -0.5f}};
  for (const Case& c : cases) {
    RcRig rig;
    rig.sticks.steer_us = c.us;
    rig.sticks.throttle_us = c.us;
    const RcOut out = rig.Run(30);
    CHECK(Near(out.steer, c.value, 1e-6f));
    CHECK(Near(out.throttle, c.value, 1e-6f));
  }
}

void test_layer_b_uses_the_mux_thresholds_and_hysteresis() {
  RcRig rig;
  rig.sticks.swa_us = 1700;  // inside the band from the start: not known
  CHECK(rig.Run(30).layer_b == LayerB::kUnknown);
  const struct {
    uint16_t us;
    LayerB expect;
  } steps[] = {{1765, LayerB::kOn},  {1700, LayerB::kOn},  {1636, LayerB::kOn},
               {1635, LayerB::kOff}, {1764, LayerB::kOff}, {1765, LayerB::kOn}};
  for (const auto& s : steps) {
    rig.sticks.swa_us = s.us;
    CHECK(rig.Run(30).layer_b == s.expect);
  }
}

void test_layer_b_is_kept_when_the_rc_is_lost() {
  RcRig rig;
  rig.sticks.swa_us = mitt::test::kSwaOnUs;
  rig.Run(50);
  rig.tx_on = false;
  const RcOut out = rig.Run(500);
  CHECK(out.lost);
  CHECK(out.layer_b == LayerB::kOn);
  rig.tx_on = true;
  rig.sticks.swa_us = mitt::test::kSwaOffUs;
  rig.Run(50);
  rig.tx_on = false;
  CHECK(rig.Run(500).layer_b == LayerB::kOff);
}

void test_fresh_frame_is_needed_after_an_eeprom_write() {
  RcRig rig;
  rig.sticks.swa_us = mitt::test::kSwaOnUs;
  rig.Run(100);
  // Part of a frame arrived before the write; the zero service saves and asks for a new frame.
  const IbusFrame partial = MakeIbusFrame(rig.sticks);
  rig.bytes.Clear();
  rig.bytes.Add(partial.bytes, 20);
  rig.now_us += kTickUs;
  rig.rc.Update(rig.bytes.Span(), rig.now_us);
  rig.rc.RequireFreshFrame();
  const uint32_t bad_before = rig.rc.bad_frames();
  const uint32_t valid_before = rig.rc.valid_frames();

  RcSticks fresh = rig.sticks;
  fresh.swc_us = mitt::test::kSwcKillUs;
  RcOut out = rig.TickWith(nullptr, 0);
  CHECK(!out.ok);    // not judged before a new frame
  CHECK(!out.lost);  // but it is not a loss (FAULT_RC_LOSS stays off)
  CHECK(out.swc == SwcPos::kUnknown);
  CHECK(out.layer_b == LayerB::kOn);  // kept
  // The rest of the old frame, then one new frame: the old bytes never make a frame.
  rig.bytes.Clear();
  rig.bytes.Add(partial.bytes + 20, sizeof(partial.bytes) - 20);
  rig.bytes.Add(MakeIbusFrame(fresh));
  rig.now_us += kTickUs;
  out = rig.rc.Update(rig.bytes.Span(), rig.now_us);
  CHECK(out.ok);
  CHECK(rig.rc.valid_frames() == valid_before + 1);
  CHECK(rig.rc.bad_frames() == bad_before);
  CHECK(out.swc == SwcPos::kUnknown);  // one frame: SwC needs two
  CHECK(rig.TickWith(&fresh, 1).swc == SwcPos::kKill);
}

void test_rc_frame_counts() {
  RcRig rig;
  rig.Run(77);  // frames at 0, 7.7, ... 77 ms
  CHECK(rig.rc.valid_frames() == 11);
  CHECK(rig.rc.bad_frames() == 0);
  IbusFrame broken = MakeIbusFrame(rig.sticks);
  broken.bytes[31] ^= 0xFF;
  rig.bytes.Clear();
  rig.bytes.Add(broken);
  rig.now_us += kTickUs;
  rig.rc.Update(rig.bytes.Span(), rig.now_us);
  CHECK(rig.rc.bad_frames() == 1);
}

// ---- EstopSense -------------------------------------------------------------------------------

// RcInput output with the RC fine: KILL, sticks centered, Layer A.
RcOut GoodRc() {
  RcOut rc;
  rc.ok = true;
  rc.lost = false;
  rc.swc = SwcPos::kKill;
  rc.sticks_centered = true;
  rc.layer_b = LayerB::kOff;
  return rc;
}

struct EstopRig {
  explicit EstopRig(bool pin_high_at_boot) { es.Begin(pin_high_at_boot); }

  EstopOut Step(bool high, uint32_t dt_us = kTickUs) {
    now_us += dt_us;
    out = es.Update(high, rc, now_us);
    return out;
  }
  // The pin at one level for `ms`.
  EstopOut Hold(bool high, uint32_t ms) {
    const uint64_t end = now_us + uint64_t{ms} * 1000u;
    while (now_us < end) Step(high);
    return out;
  }
  // Ticks at HIGH until RELEASED (at most 3 s); the time it took.
  uint64_t ReleaseUs() {
    const uint64_t start = now_us;
    while (Step(true).phase != EstopPhase::kReleased && now_us - start < 3000000u) {
    }
    return now_us - start;
  }

  EstopSense es;
  RcOut rc = GoodRc();
  uint64_t now_us = 0;
  EstopOut out;
};

void test_boot_with_the_pin_high_is_holdoff_with_z1() {
  EstopRig rig(/*pin_high_at_boot=*/true);
  CHECK(rig.es.phase() == EstopPhase::kHoldoff);
  CHECK(rig.es.z1());
  CHECK(rig.Hold(true, 990).phase == EstopPhase::kHoldoff);  // 1 s from the first tick
  CHECK(rig.Hold(true, 20).phase == EstopPhase::kReleased);
  CHECK(rig.out.z1);  // no long cycle: still suspected
}

void test_boot_with_the_pin_low_is_pressed_without_z1() {
  EstopRig rig(/*pin_high_at_boot=*/false);
  CHECK(rig.es.phase() == EstopPhase::kPressed);
  CHECK(!rig.es.z1());
  CHECK(rig.Hold(false, 100).phase == EstopPhase::kPressed);
  CHECK(!rig.out.z1);
}

void test_low_is_pressed_in_the_same_tick_from_every_phase() {
  EstopRig rig(true);
  CHECK(rig.Step(false).phase == EstopPhase::kPressed);  // from HOLDOFF
  rig.ReleaseUs();
  CHECK(rig.out.phase == EstopPhase::kReleased);
  CHECK(rig.Step(false).phase == EstopPhase::kPressed);  // from RELEASED, one sample
}

void test_high_must_last_20_ms_to_leave_pressed() {
  EstopRig rig(false);
  rig.Hold(false, 100);
  rig.Hold(true, 15);
  CHECK(rig.out.phase == EstopPhase::kPressed);
  rig.Step(false);  // a bounce: the 20 ms start over
  for (int i = 0; i < 4; ++i) CHECK(rig.Step(true).phase == EstopPhase::kPressed);  // 0..14.4 ms
  CHECK(rig.Step(true).phase == EstopPhase::kPressed);                              // 19.2 ms
  CHECK(rig.Step(true).phase == EstopPhase::kHoldoff);                              // 24 ms
}

void test_low_in_holdoff_starts_the_holdoff_over() {
  EstopRig rig(false);
  rig.Hold(false, 100);
  rig.Hold(true, 900);
  CHECK(rig.out.phase == EstopPhase::kHoldoff);
  rig.Step(false);
  CHECK(rig.out.phase == EstopPhase::kPressed);
  const uint64_t us = rig.ReleaseUs();
  CHECK(us >= 1020000u);  // 20 ms of HIGH, then the whole 1 s again
  CHECK(us <= 1020000u + 3 * kTickUs);
}

void test_released_1_s_after_holdoff_begins() {
  EstopRig rig(false);
  rig.Hold(false, 100);
  while (rig.Step(true).phase != EstopPhase::kHoldoff) {
  }
  const uint64_t holdoff_at = rig.now_us;
  while (rig.Step(true).phase != EstopPhase::kReleased) {
  }
  CHECK(rig.now_us - holdoff_at >= 1000000u);
  CHECK(rig.now_us - holdoff_at < 1000000u + kTickUs);
}

void test_long_cycle_clears_z1() {
  EstopRig rig(true);  // Z1 from boot
  rig.ReleaseUs();
  rig.Hold(false, 2100);  // PRESSED longer than T_press = 2 s
  CHECK(rig.out.z1);      // not yet: the release must be clean too
  rig.ReleaseUs();
  CHECK(rig.out.phase == EstopPhase::kReleased);
  CHECK(!rig.out.z1);
}

void test_press_of_2_s_or_less_is_no_long_cycle() {
  // The press time runs from entering PRESSED to its last LOW sample, so exactly 2 s is short.
  EstopRig rig(true);
  rig.ReleaseUs();
  rig.Step(false);
  rig.Step(false, 2000000u);  // the last LOW exactly 2 s after the first
  rig.ReleaseUs();
  CHECK(rig.out.z1);
  rig.Step(false);
  rig.Step(false, 2000000u + 1u);
  rig.ReleaseUs();
  CHECK(!rig.out.z1);
}

void test_short_lows_never_clear_z1() {
  EstopRig rig(true);
  rig.ReleaseUs();
  for (int i = 0; i < 20; ++i) {  // noise, a connector, a dip of the logic battery
    rig.Step(false);
    rig.ReleaseUs();
  }
  CHECK(rig.out.z1);
}

void test_z1_set_when_layer_b_is_on_and_sticks_are_off_center_during_release() {
  EstopRig rig(false);  // no Z1 at boot
  rig.Hold(false, 2500);
  rig.rc.layer_b = LayerB::kOn;
  rig.rc.sticks_centered = false;  // the MDDS30 would learn the stick as neutral
  rig.Hold(true, 200);
  CHECK(rig.out.phase == EstopPhase::kHoldoff);
  CHECK(rig.out.z1);  // set at once
  rig.rc = GoodRc();
  rig.ReleaseUs();
  CHECK(rig.out.z1);  // the long press does not clear it: this release was spoiled

  EstopRig centered(true);  // Layer B on with the sticks centered is a clean release
  centered.ReleaseUs();
  centered.Hold(false, 2500);
  centered.rc.layer_b = LayerB::kOn;
  centered.ReleaseUs();
  CHECK(!centered.out.z1);
}

// 04 §4.3 (2) "during" the release: a late tick's earlier frame with Layer B on and a stick off
// centre counts even when the tick's last frame is centred (RcOut::zero_risk_frame).
void test_z1_set_when_any_frame_of_the_release_shows_layer_b_with_a_stick_off_centre() {
  EstopRig rig(false);
  rig.Hold(false, 2500);
  rig.rc.layer_b = LayerB::kOn;  // the sticks centred: a clean release so far
  rig.Hold(true, 100);
  CHECK(rig.out.phase == EstopPhase::kHoldoff);
  CHECK(!rig.out.z1);
  rig.rc.zero_risk_frame = true;  // one late tick
  rig.Step(true);
  rig.rc.zero_risk_frame = false;
  CHECK(rig.out.z1);
  rig.ReleaseUs();
  CHECK(rig.out.z1);  // and the cycle is spoiled
}

void test_z1_set_when_the_rc_is_not_ok_or_layer_b_unknown_during_release() {
  for (int c = 0; c < 2; ++c) {
    EstopRig rig(false);
    rig.Hold(false, 2500);
    if (c == 0) {
      rig.rc.ok = false;  // RC lost (or no fresh frame yet)
      rig.rc.lost = true;
    } else {
      rig.rc.layer_b = LayerB::kUnknown;
    }
    rig.Step(true);  // the pin goes HIGH: the MDDS30 powers up now
    CHECK(rig.out.z1);
    rig.rc = GoodRc();
    rig.ReleaseUs();
    CHECK(rig.out.z1);
  }
}

void test_rc_state_while_the_pin_is_low_is_not_judged() {
  // Pressed, the MDDS30 has no power: what the RC does then cannot teach it a neutral.
  EstopRig rig(false);
  rig.rc.ok = false;
  rig.rc.lost = true;
  rig.rc.layer_b = LayerB::kUnknown;
  rig.Hold(false, 2500);
  CHECK(!rig.out.z1);
  rig.rc = GoodRc();
  rig.ReleaseUs();
  CHECK(!rig.out.z1);
}

void test_spoiled_release_needs_a_new_long_press() {
  EstopRig rig(true);
  rig.ReleaseUs();
  rig.Hold(false, 2500);
  rig.rc.ok = false;  // one tick of RC trouble during the release
  rig.Step(true);
  rig.rc = GoodRc();
  rig.ReleaseUs();
  CHECK(rig.out.z1);
  rig.Hold(false, 2500);  // a new long press, clean release
  rig.ReleaseUs();
  CHECK(!rig.out.z1);
}

void test_bounce_after_the_debounce_starts_a_new_short_press() {
  EstopRig rig(true);
  rig.ReleaseUs();
  rig.Hold(false, 2500);
  rig.Hold(true, 100);  // HOLDOFF
  rig.Step(false);      // one LOW: a new PRESSED, one tick long
  rig.ReleaseUs();
  CHECK(rig.out.z1);  // that press was short
}

void test_bounce_inside_the_debounce_keeps_the_long_press() {
  // Release bounce ends within 20 ms (relay board validation §7): still PRESSED, still long.
  EstopRig rig(true);
  rig.ReleaseUs();
  rig.Hold(false, 2500);
  rig.Step(true);
  rig.Step(false);
  rig.Step(true);
  rig.Step(true);
  rig.Step(false);
  rig.ReleaseUs();
  CHECK(!rig.out.z1);
}

}  // namespace

int main() {
  RUN_TEST(test_angle_is_not_trusted_at_boot);
  RUN_TEST(test_angle_is_trusted_after_200_ms_of_good_samples);
  RUN_TEST(test_failed_read_faults_at_once_and_shows_the_last_good_angle);
  RUN_TEST(test_lost_magnet_faults_at_once_and_shows_the_last_good_angle);
  RUN_TEST(test_one_bad_sample_restarts_the_200_ms);
  RUN_TEST(test_range_is_theta_R_minus_3_to_theta_L_plus_3_deg);
  RUN_TEST(test_rate_limit_is_600_deg_per_s_times_the_real_dt);
  RUN_TEST(test_stuck_bus_rests_reads_for_100_ms_after_the_read);
  RUN_TEST(test_short_failures_do_not_rest_reads);
  RUN_TEST(test_no_c0_is_not_calibrated);
  RUN_TEST(test_centre_outside_the_travel_is_not_calibrated);
  RUN_TEST(test_live_angle_is_shown_even_when_a_check_fails);
  RUN_TEST(test_rate_jump_that_stays_latches_the_reference);
  RUN_TEST(test_value_fault_marks_magnet_range_and_rate_faults_only);
  RUN_TEST(test_continuous_motion_through_a_range_fault_does_not_latch);
  RUN_TEST(test_magnet_fault_with_the_angle_back_in_place_recovers);
  RUN_TEST(test_magnet_fault_with_the_angle_moved_latches);
  RUN_TEST(test_small_change_across_a_magnet_fault_is_accepted);
  RUN_TEST(test_failed_reads_only_are_not_compared);
  RUN_TEST(test_value_fault_before_any_good_value_is_not_compared);
  RUN_TEST(test_only_an_end_check_zero_clears_the_latch);
  RUN_TEST(test_a_zero_restarts_the_200_ms);
  RUN_TEST(test_angle_wraps_across_the_raw_seam);
  RUN_TEST(test_trust_survives_the_32_bit_micros_wrap);
  RUN_TEST(test_negative_k_still_reads_left_as_positive);
  RUN_TEST(test_one_wheel_rev_per_second_is_one_circumference_per_second);
  RUN_TEST(test_drive_ticks_sign_applies_to_count_and_speed);
  RUN_TEST(test_still_wheel_is_zero_and_stopped);
  RUN_TEST(test_stuck_channel_flicker_is_no_motion);
  RUN_TEST(test_net_motion_of_one_tick_is_stopped_two_is_not);
  RUN_TEST(test_count_wrap_keeps_the_speed);
  RUN_TEST(test_speed_returns_to_zero_one_window_after_stopping);
  RUN_TEST(test_window_is_at_least_200_ms_with_late_ticks);
  RUN_TEST(test_first_samples_use_the_time_since_boot);
  RUN_TEST(test_ibus_resyncs_on_the_header_after_junk);
  RUN_TEST(test_ibus_bad_checksum_is_counted_and_keeps_the_last_channels);
  RUN_TEST(test_ibus_fresh_decoder_has_no_channels);
  RUN_TEST(test_ibus_checksum_is_0xffff_minus_the_sum_of_30_bytes);
  RUN_TEST(test_ibus_frame_split_across_ticks_is_decoded);
  RUN_TEST(test_ibus_reset_drops_a_partial_frame);
  RUN_TEST(test_ibus_channel_value_is_the_low_12_bits_of_the_word);
  RUN_TEST(test_rc_is_lost_until_the_first_valid_frame);
  RUN_TEST(test_rc_is_lost_100_ms_after_the_last_valid_frame);
  RUN_TEST(test_rc_is_lost_at_exactly_100_ms_the_stopped_side);
  RUN_TEST(test_used_channel_outside_900_2100_us_is_a_bad_frame);
  RUN_TEST(test_bad_frames_do_not_hold_off_rc_loss);
  RUN_TEST(test_swc_is_confirmed_by_2_frames_in_a_row);
  RUN_TEST(test_kill_frame_is_a_valid_kill_frame_of_this_tick_with_kill_confirmed);
  RUN_TEST(test_zero_risk_frame_is_any_frame_with_layer_b_on_and_a_stick_off_centre);
  RUN_TEST(test_swc_thresholds_are_those_of_bench_ibus_monitor);
  RUN_TEST(test_one_frame_flicker_does_not_change_swc);
  RUN_TEST(test_kill_to_manual_is_one_arm_request);
  RUN_TEST(test_manual_at_boot_is_no_arm_request);
  RUN_TEST(test_rc_loss_forgets_swc_so_kill_is_needed_again);
  RUN_TEST(test_a_gap_that_no_tick_saw_still_forgets_swc);
  RUN_TEST(test_manual_to_auto_is_an_autonomous_request);
  RUN_TEST(test_edge_taken_back_in_the_same_tick_is_no_edge);
  RUN_TEST(test_kill_confirmed_inside_one_tick_is_reported_even_if_taken_back);
  RUN_TEST(test_sticks_are_centered_strictly_inside_the_5_percent_deadband);
  RUN_TEST(test_override_is_a_stick_at_30_percent_or_more);
  RUN_TEST(test_sticks_are_minus_1_to_plus_1_and_0_in_the_deadband);
  RUN_TEST(test_layer_b_uses_the_mux_thresholds_and_hysteresis);
  RUN_TEST(test_layer_b_is_kept_when_the_rc_is_lost);
  RUN_TEST(test_fresh_frame_is_needed_after_an_eeprom_write);
  RUN_TEST(test_rc_frame_counts);
  RUN_TEST(test_boot_with_the_pin_high_is_holdoff_with_z1);
  RUN_TEST(test_boot_with_the_pin_low_is_pressed_without_z1);
  RUN_TEST(test_low_is_pressed_in_the_same_tick_from_every_phase);
  RUN_TEST(test_high_must_last_20_ms_to_leave_pressed);
  RUN_TEST(test_low_in_holdoff_starts_the_holdoff_over);
  RUN_TEST(test_released_1_s_after_holdoff_begins);
  RUN_TEST(test_long_cycle_clears_z1);
  RUN_TEST(test_press_of_2_s_or_less_is_no_long_cycle);
  RUN_TEST(test_short_lows_never_clear_z1);
  RUN_TEST(test_z1_set_when_layer_b_is_on_and_sticks_are_off_center_during_release);
  RUN_TEST(test_z1_set_when_any_frame_of_the_release_shows_layer_b_with_a_stick_off_centre);
  RUN_TEST(test_z1_set_when_the_rc_is_not_ok_or_layer_b_unknown_during_release);
  RUN_TEST(test_rc_state_while_the_pin_is_low_is_not_judged);
  RUN_TEST(test_spoiled_release_needs_a_new_long_press);
  RUN_TEST(test_bounce_after_the_debounce_starts_a_new_short_press);
  RUN_TEST(test_bounce_inside_the_debounce_keeps_the_long_press);
  return TestSummary("test_input");
}
