// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Status (04 §9.4): StatusBuilder, and the stage-3 DbwLogic status (06 §8): mode from the
// Supervisor (ARMING shows 0), FAULT_ENCODER = !angle_ok and FAULT_RC_LOSS = no i-BUS frame for
// 100 ms, nothing else yet; the setpoint is the measured angle while there is no steering loop.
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
#include "sim/logic_rig.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::core::AngleOut;
using mitt::core::DbwMode;
using mitt::core::StatusBuilder;
using mitt::core::StatusReport;
using mitt::core::SupervisorState;
using mitt::core::TickInputs;
using mitt::core::TickOutputs;
using mitt::core::WheelOut;
using mitt::test::BootAndArm;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::LogicRig;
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

// ---- the stage-3 DbwLogic status --------------------------------------------------------------

void test_status_shows_the_encoder_fault_until_angle_ok() {
  LogicRig rig;  // the transmitter is on, so RC_LOSS is clear
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.angle = Good(kC0 + 10);
  TickOutputs out = rig.Tick();
  CHECK(out.status.mode == DbwMode::kEstop);
  CHECK(out.status.faults == mitt::core::kFaultEncoder);
  for (int i = 0; i < 50; ++i) {
    rig.wheel_ticks = i;
    out = rig.Tick();
  }
  CHECK(out.status.faults == 0);  // 240 ms of good samples
  CHECK(out.status.mode == DbwMode::kEstop);
  CHECK(out.status.drive_ticks == 49);
  CHECK(out.status.steering_setpoint == out.status.steering_angle);  // the loop is off
  CHECK(fabsf(out.status.steering_angle - 10 * (360.0f / 4096.0f) * mitt::core::kRadPerDeg) <
        1e-5f);
  CHECK(out.status.stamp_us == rig.now_us);
}

void test_status_shows_rc_loss_without_frames_and_clears_with_frames() {
  LogicRig rig;
  rig.Boot(kC0, false);
  rig.tx_on = false;
  CHECK((rig.Run(300).status.faults & mitt::core::kFaultRcLoss) != 0);  // none since boot
  rig.tx_on = true;
  CHECK(rig.Run(20).status.faults == 0);
  rig.tx_on = false;  // the last frame came at most 7.7 ms before this
  CHECK((rig.Run(85).status.faults & mitt::core::kFaultRcLoss) == 0);
  CHECK((rig.Run(30).status.faults & mitt::core::kFaultRcLoss) != 0);  // 100 ms without a frame
}

void test_status_mode_is_0_while_arming_and_1_in_manual_rc() {
  LogicRig rig;
  rig.Boot(kC0, false);
  rig.sticks.swc_us = mitt::test::kSwcKillUs;
  rig.Run(300);
  rig.estop_high = true;
  rig.Run(1100);
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  CHECK(rig.RunUntil([](const LogicRig& r) { return r.state() == SupervisorState::kArming; }, 100));
  CHECK(rig.out.status.mode == DbwMode::kEstop);  // ARMING shows as ESTOP (0)
  CHECK(rig.out.status.steering_setpoint == rig.out.status.steering_angle);
  CHECK(
      rig.RunUntil([](const LogicRig& r) { return r.state() == SupervisorState::kManualRc; }, 200));
  CHECK(rig.out.status.mode == DbwMode::kManualRc);
  CHECK(rig.out.status.faults == 0);
  CHECK(rig.out.status.steering_setpoint == rig.out.status.steering_angle);  // no loop yet
}

void test_stage3_reports_no_fault_it_does_not_judge() {
  // Commands and the controllers come in stages 4-5: their bits stay clear (06 §8).
  LogicRig rig;
  CHECK(BootAndArm(rig));
  const TickOutputs out = rig.Run(500);
  CHECK(out.status.mode == DbwMode::kManualRc);
  rig.tx_on = false;  // and in ESTOP after an RC loss
  const TickOutputs lost = rig.Run(500);
  for (const TickOutputs* o : {&out, &lost}) {
    CHECK((o->status.faults & mitt::core::kFaultSetpointStale) == 0);
    CHECK((o->status.faults & mitt::core::kFaultAtLimit) == 0);
    CHECK((o->status.faults & mitt::core::kFaultStall) == 0);
    CHECK((o->status.faults & mitt::core::kFaultOverCurrent) == 0);
  }
  CHECK(lost.status.mode == DbwMode::kEstop);
  CHECK(lost.status.faults == mitt::core::kFaultRcLoss);
}

}  // namespace

int main() {
  RUN_TEST(test_setpoint_equals_angle_in_neutral);
  RUN_TEST(test_arming_shows_mode_0_and_setpoint_equals_angle);
  RUN_TEST(test_mode_comes_from_the_supervisor_state);
  RUN_TEST(test_stamp_is_the_as5600_sample_time);
  RUN_TEST(test_wheel_and_faults_pass_through);
  RUN_TEST(test_status_shows_the_encoder_fault_until_angle_ok);
  RUN_TEST(test_status_shows_rc_loss_without_frames_and_clears_with_frames);
  RUN_TEST(test_status_mode_is_0_while_arming_and_1_in_manual_rc);
  RUN_TEST(test_stage3_reports_no_fault_it_does_not_judge);
  return TestSummary("test_status");
}
