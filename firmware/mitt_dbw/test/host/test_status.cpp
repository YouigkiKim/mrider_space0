// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Status (04 §9.4): StatusBuilder, and the stage-2 DbwLogic status (06 §8 "same as Stage 0":
// mode 0, FAULT_ENCODER = !angle_ok, nothing else yet).
//   ./test/host/run_host_tests.sh

#include <math.h>
#include <stdint.h>

#include "check.h"
#include "config/mitt_config.h"
#include "core/dbw_logic.h"
#include "core/input/angle_check.h"
#include "core/input/wheel_speed.h"
#include "core/status_builder.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::core::AngleOut;
using mitt::core::BootInputs;
using mitt::core::DbwLogic;
using mitt::core::DbwMode;
using mitt::core::StatusBuilder;
using mitt::core::StatusReport;
using mitt::core::SupervisorState;
using mitt::core::TickInputs;
using mitt::core::TickOutputs;
using mitt::core::WheelOut;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::Vehicle2Like;

AngleOut Angle(float rad, bool ok) {
  AngleOut a;
  a.angle_rad = rad;
  a.ok = ok;
  return a;
}

WheelOut Wheel(float mps, int32_t ticks) {
  WheelOut w;
  w.speed_mps = mps;
  w.drive_ticks = ticks;
  return w;
}

void test_setpoint_equals_angle_in_neutral() {
  const StatusReport r = StatusBuilder().Build(SupervisorState::kEstopNeutral, 0,
                                               Angle(0.12f, true), Wheel(0.0f, 0), TickInputs{});
  CHECK(r.steering_setpoint == r.steering_angle);
  CHECK(r.steering_angle == 0.12f);
}

void test_arming_shows_mode_0_and_setpoint_equals_angle() {
  const StatusReport r = StatusBuilder().Build(SupervisorState::kArming, 0, Angle(-0.2f, true),
                                               Wheel(0.0f, 0), TickInputs{});
  CHECK(r.mode == DbwMode::kEstop);
  CHECK(r.steering_setpoint == -0.2f);
}

void test_mode_comes_from_the_supervisor_state() {
  CHECK(StatusBuilder::ToMode(SupervisorState::kEstopCentering) == DbwMode::kEstop);
  CHECK(StatusBuilder::ToMode(SupervisorState::kEstopNeutral) == DbwMode::kEstop);
  CHECK(StatusBuilder::ToMode(SupervisorState::kArming) == DbwMode::kEstop);
  CHECK(StatusBuilder::ToMode(SupervisorState::kManualRc) == DbwMode::kManualRc);
  CHECK(StatusBuilder::ToMode(SupervisorState::kAutonomous) == DbwMode::kAutonomous);
  // DbwStatus.msg MODE_* (also static_assert-ed in src/uros/dbw_node.cpp)
  CHECK(static_cast<int>(DbwMode::kEstop) == 0);
  CHECK(static_cast<int>(DbwMode::kManualRc) == 1);
  CHECK(static_cast<int>(DbwMode::kAutonomous) == 2);
}

void test_stamp_is_the_as5600_sample_time() {
  TickInputs in;
  in.now_us = 123456789;
  const StatusReport r = StatusBuilder().Build(SupervisorState::kEstopNeutral, 0, Angle(0.0f, true),
                                               Wheel(0.0f, 0), in);
  CHECK(r.stamp_us == 123456789);
}

void test_wheel_and_faults_pass_through() {
  const StatusReport r =
      StatusBuilder().Build(SupervisorState::kEstopNeutral, mitt::core::kFaultEncoder,
                            Angle(0.0f, false), Wheel(-0.25f, -77), TickInputs{});
  CHECK(r.wheel_speed == -0.25f);
  CHECK(r.drive_ticks == -77);
  CHECK(r.faults == mitt::core::kFaultEncoder);
}

// ---- the stage-2 DbwLogic status --------------------------------------------------------------

TickOutputs TickAt(DbwLogic& logic, uint64_t now_us, uint16_t raw, int32_t wheel) {
  TickInputs in;
  in.now_us = now_us;
  in.angle = Good(raw);
  in.wheel_ticks = wheel;
  return logic.Update(in);
}

void test_stage2_status_is_mode_0_with_the_encoder_fault_until_angle_ok() {
  DbwLogic logic(Vehicle2Like());
  logic.Begin(BootInputs{kC0});
  uint64_t now = 0;
  TickOutputs out = TickAt(logic, now += mitt::config::kTickUs, kC0 + 10, 0);
  CHECK(out.status.mode == DbwMode::kEstop);
  CHECK(out.status.faults == mitt::core::kFaultEncoder);
  for (int i = 0; i < 50; ++i) out = TickAt(logic, now += mitt::config::kTickUs, kC0 + 10, i);
  CHECK(out.status.faults == 0);  // 240 ms of good samples
  CHECK(out.status.mode == DbwMode::kEstop);
  CHECK(out.status.drive_ticks == 49);
  CHECK(out.status.steering_setpoint == out.status.steering_angle);  // the loop is off
  CHECK(fabsf(out.status.steering_angle - 10 * (360.0f / 4096.0f) * mitt::core::kRadPerDeg) <
        1e-5f);
  CHECK(out.status.stamp_us == now);
}

void test_stage2_reports_no_fault_it_does_not_judge() {
  // RC, commands and the controllers come in stages 3-5: their bits stay clear (06 §8).
  DbwLogic logic(Vehicle2Like());
  logic.Begin(BootInputs{kC0});
  uint64_t now = 0;
  TickOutputs out;
  for (int i = 0; i < 100; ++i) out = TickAt(logic, now += mitt::config::kTickUs, kC0, 0);
  CHECK((out.status.faults & mitt::core::kFaultSetpointStale) == 0);
  CHECK((out.status.faults & mitt::core::kFaultRcLoss) == 0);
  CHECK((out.status.faults & mitt::core::kFaultAtLimit) == 0);
  CHECK((out.status.faults & mitt::core::kFaultStall) == 0);
  CHECK((out.status.faults & mitt::core::kFaultOverCurrent) == 0);
}

}  // namespace

int main() {
  RUN_TEST(test_setpoint_equals_angle_in_neutral);
  RUN_TEST(test_arming_shows_mode_0_and_setpoint_equals_angle);
  RUN_TEST(test_mode_comes_from_the_supervisor_state);
  RUN_TEST(test_stamp_is_the_as5600_sample_time);
  RUN_TEST(test_wheel_and_faults_pass_through);
  RUN_TEST(test_stage2_status_is_mode_0_with_the_encoder_fault_until_angle_ok);
  RUN_TEST(test_stage2_reports_no_fault_it_does_not_judge);
  return TestSummary("test_status");
}
