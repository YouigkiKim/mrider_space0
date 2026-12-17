// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Calibration (04 §4.1, §9.2, 06 §8): steer_geometry (c0 -> end angles, limits, AngleCheck range)
// and c0_record (the Stage 0 EEPROM format, a missing or corrupt record = "not calibrated").
// ZeroGate (the zero service checks) joins this file in stage 3.
//   ./test/host/run_host_tests.sh

#include <math.h>
#include <stdint.h>
#include <string.h>

#include <optional>

#include "check.h"
#include "config/mitt_config.h"
#include "core/calibration/c0_record.h"
#include "core/calibration/steer_geometry.h"
#include "core/dbw_logic.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::core::BootInputs;
using mitt::core::C0Record;
using mitt::core::ComputeSteerGeometry;
using mitt::core::DbwLogic;
using mitt::core::MakeC0Record;
using mitt::core::ParseC0Record;
using mitt::core::SteerGeometry;
using mitt::core::TickInputs;
using mitt::core::WrapCounts;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::Vehicle2Like;

constexpr float kK = 360.0f / 4096.0f;

bool Near(float a, float b, float tol = 1e-4f) { return fabsf(a - b) <= tol; }

// ---- steer_geometry ---------------------------------------------------------------------------

void test_end_angles_come_from_the_raw_ends_and_c0() {
  const SteerGeometry g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  CHECK(g.valid);
  CHECK(Near(g.theta_left_deg, kK * (2225 - 2048)));   // +15.56 deg
  CHECK(Near(g.theta_right_deg, kK * (1815 - 2048)));  // -20.48 deg
}

void test_lines_lie_inside_each_end() {
  const SteerGeometry g = ComputeSteerGeometry(Vehicle2Like(), kC0);
  // 04 §6: target limit end - 1.5 deg, LIM end - 1 deg, runaway end - 0.5 deg; 04 §4.1: +-3 deg.
  CHECK(Near(g.target_left_deg, g.theta_left_deg - 1.5f));
  CHECK(Near(g.target_right_deg, g.theta_right_deg + 1.5f));
  CHECK(Near(g.lim_left_deg, g.theta_left_deg - 1.0f));
  CHECK(Near(g.lim_right_deg, g.theta_right_deg + 1.0f));
  CHECK(Near(g.runaway_left_deg, g.theta_left_deg - 0.5f));
  CHECK(Near(g.runaway_right_deg, g.theta_right_deg + 0.5f));
  CHECK(Near(g.check_max_deg, g.theta_left_deg + 3.0f));
  CHECK(Near(g.check_min_deg, g.theta_right_deg - 3.0f));
}

void test_rezero_moves_limits() {
  // A zero 10 counts to the left moves every line 10 counts to the right: the limits follow the
  // real ends instead of staying at stored angles (04 §4.1).
  const SteerGeometry a = ComputeSteerGeometry(Vehicle2Like(), kC0);
  const SteerGeometry b = ComputeSteerGeometry(Vehicle2Like(), uint16_t{kC0 + 10});
  const float shift = -10 * kK;
  CHECK(Near(b.theta_left_deg - a.theta_left_deg, shift));
  CHECK(Near(b.theta_right_deg - a.theta_right_deg, shift));
  CHECK(Near(b.target_left_deg - a.target_left_deg, shift));
  CHECK(Near(b.target_right_deg - a.target_right_deg, shift));
  CHECK(Near(b.lim_left_deg - a.lim_left_deg, shift));
  CHECK(Near(b.check_min_deg - a.check_min_deg, shift));
}

void test_first_zero_creates_the_limits() {
  const SteerGeometry none = ComputeSteerGeometry(Vehicle2Like(), std::nullopt);
  CHECK(!none.has_c0);
  CHECK(!none.valid);
  CHECK(none.k_deg_per_count == kK);  // differences still work without c0
  const SteerGeometry first = ComputeSteerGeometry(Vehicle2Like(), kC0);
  CHECK(first.valid);
  CHECK(first.target_left_deg > 0.0f && first.target_right_deg < 0.0f);
}

void test_centre_outside_the_travel_is_not_calibrated() {
  CHECK(!ComputeSteerGeometry(Vehicle2Like(), uint16_t{2300}).valid);  // beyond c_L = 2225
  CHECK(!ComputeSteerGeometry(Vehicle2Like(), uint16_t{1700}).valid);  // beyond c_R = 1815
  CHECK(ComputeSteerGeometry(Vehicle2Like(), uint16_t{2200}).valid);
}

void test_negative_k_vehicle_has_theta_L_positive() {
  const SteerGeometry g = ComputeSteerGeometry(mitt::test::NegativeK(), kC0);
  CHECK(g.valid);
  CHECK(g.theta_left_deg > 0.0f && g.theta_right_deg < 0.0f);
}

void test_raw_differences_wrap_at_half_a_turn() {
  CHECK(WrapCounts(0) == 0);
  CHECK(WrapCounts(2047) == 2047);
  CHECK(WrapCounts(2048) == -2048);
  CHECK(WrapCounts(-2048) == -2048);
  CHECK(WrapCounts(-2049) == 2047);
  CHECK(WrapCounts(4090 - 10) == -16);
  CHECK(WrapCounts(10 - 4090) == 16);
  CHECK(WrapCounts(-4095) == 1);
}

// ---- c0_record --------------------------------------------------------------------------------

void test_c0_record_round_trips() {
  for (uint16_t c0 : {uint16_t{0}, uint16_t{2048}, uint16_t{4095}}) {
    const std::optional<uint16_t> back = ParseC0Record(MakeC0Record(c0));
    CHECK(back.has_value() && *back == c0);
  }
}

void test_record_saved_by_stage0_is_read_as_is() {
  // The bytes Stage 0 src/calibration.cpp wrote for c0 = 0x0123: magic "MDZ0" = 0x4D445A30, c0,
  // ~c0, little-endian (EEPROM.put of its Record).
  const uint8_t bytes[8] = {0x30, 0x5A, 0x44, 0x4D, 0x23, 0x01, 0xDC, 0xFE};
  C0Record r;
  memcpy(&r, bytes, sizeof(r));
  const std::optional<uint16_t> c0 = ParseC0Record(r);
  CHECK(c0.has_value() && *c0 == 0x0123);
  CHECK(mitt::config::kC0RecordAddress == 0);
}

void test_broken_record_is_not_calibrated() {
  C0Record erased;
  memset(&erased, 0xFF, sizeof(erased));  // never written: erased flash
  CHECK(!ParseC0Record(erased).has_value());

  C0Record wrong_magic = MakeC0Record(2048);
  wrong_magic.magic = 0x4D445A31;
  CHECK(!ParseC0Record(wrong_magic).has_value());

  C0Record half_written = MakeC0Record(2048);
  half_written.check = 0;
  CHECK(!ParseC0Record(half_written).has_value());

  C0Record out_of_range{mitt::config::kC0RecordMagic, 4096, static_cast<uint16_t>(~4096u)};
  CHECK(!ParseC0Record(out_of_range).has_value());
}

// ---- DbwLogic: the one ApplyC0 path -------------------------------------------------------------

bool TrustedAfter(DbwLogic& logic, uint16_t raw, uint32_t ms, uint64_t& now_us) {
  bool ok = false;
  for (uint32_t t = 0; t < ms * 1000u; t += mitt::config::kTickUs) {
    TickInputs in;
    now_us += mitt::config::kTickUs;
    in.now_us = now_us;
    in.angle = Good(raw);
    ok = logic.Update(in).status.faults == 0;
  }
  return ok;
}

void test_boot_without_c0_is_not_calibrated() {
  DbwLogic logic(Vehicle2Like());
  logic.Begin(BootInputs{std::nullopt});
  uint64_t now = 0;
  CHECK(!TrustedAfter(logic, kC0, 1000, now));
  CHECK(!logic.geometry().valid);
}

void test_first_zero_after_boot_without_c0_makes_the_angle_usable() {
  DbwLogic logic(Vehicle2Like());
  logic.Begin(BootInputs{std::nullopt});
  uint64_t now = 0;
  TrustedAfter(logic, kC0, 300, now);
  logic.ApplyC0(kC0, /*end_check_ok=*/false);
  CHECK(logic.geometry().valid);
  CHECK(!TrustedAfter(logic, kC0, 190, now));  // the 200 ms start at the zero
  CHECK(TrustedAfter(logic, kC0, 20, now));
}

void test_rezero_restarts_the_200_ms_recovery() {
  DbwLogic logic(Vehicle2Like());
  logic.Begin(BootInputs{kC0});
  uint64_t now = 0;
  CHECK(TrustedAfter(logic, kC0, 300, now));
  logic.ApplyC0(uint16_t{kC0 + 5}, /*end_check_ok=*/false);
  TickInputs in;
  in.now_us = now + mitt::config::kTickUs;
  in.angle = Good(kC0);
  CHECK(logic.Update(in).status.faults == mitt::core::kFaultEncoder);
}

}  // namespace

int main() {
  RUN_TEST(test_end_angles_come_from_the_raw_ends_and_c0);
  RUN_TEST(test_lines_lie_inside_each_end);
  RUN_TEST(test_rezero_moves_limits);
  RUN_TEST(test_first_zero_creates_the_limits);
  RUN_TEST(test_centre_outside_the_travel_is_not_calibrated);
  RUN_TEST(test_negative_k_vehicle_has_theta_L_positive);
  RUN_TEST(test_raw_differences_wrap_at_half_a_turn);
  RUN_TEST(test_c0_record_round_trips);
  RUN_TEST(test_record_saved_by_stage0_is_read_as_is);
  RUN_TEST(test_broken_record_is_not_calibrated);
  RUN_TEST(test_boot_without_c0_is_not_calibrated);
  RUN_TEST(test_first_zero_after_boot_without_c0_makes_the_angle_usable);
  RUN_TEST(test_rezero_restarts_the_200_ms_recovery);
  return TestSummary("test_calibration");
}
