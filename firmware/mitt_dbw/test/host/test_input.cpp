// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Input judgement (04 §4): AngleCheck (§4.1) and WheelSpeed (§7). The Stage 0 cases of
// test_sensors.cpp that still apply are here, rewritten for the 04 rules (the range is now
// theta_R - 3 .. theta_L + 3 deg, the rate limit scales with dt, time is 64-bit, no c0 is
// "not calibrated"). IbusDecoder, RcInput, EstopSense and CommandFreshness join in stages 3-5.
//   ./test/host/run_host_tests.sh

#include <math.h>
#include <stdint.h>

#include <optional>

#include "check.h"
#include "config/mitt_config.h"
#include "core/calibration/steer_geometry.h"
#include "core/input/angle_check.h"
#include "core/input/wheel_speed.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::config::kTickUs;
using mitt::core::AngleCheck;
using mitt::core::AngleOut;
using mitt::core::AngleSample;
using mitt::core::ComputeSteerGeometry;
using mitt::core::I2cStatus;
using mitt::core::kRadPerDeg;
using mitt::core::VehicleParams;
using mitt::core::WheelOut;
using mitt::core::WheelSpeed;
using mitt::test::Failed;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::NoMagnet;
using mitt::test::RawForDeg;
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
  return TestSummary("test_input");
}
