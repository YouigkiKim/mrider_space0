// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Supervisor (04 §5) at stage 3 (06 §8): the arm conditions (with the S1, A1 and Z1 defaults of
// 04 §11), arm as an edge that is never queued, ARMING for 100 ms, every stop condition straight
// to ESTOP-NEUTRAL (no CENTERING yet), AUTONOMOUS out of reach without commands, the fault bits,
// EstopNeutral() false in ARMING and the driving states, and latches that arm, NEUTRAL and a long
// E-stop cycle do not clear (the angle reference latch; Z1 only by the long cycle).
//   ./test/host/run_host_tests.sh

#include <stdint.h>

#include <optional>

#include "check.h"
#include "config/mitt_config.h"
#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/supervisor.h"
#include "core/types.h"
#include "sim/logic_rig.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::config::kTickUs;
using mitt::core::AngleOut;
using mitt::core::EstopOut;
using mitt::core::EstopPhase;
using mitt::core::FromLastTick;
using mitt::core::LayerB;
using mitt::core::RcOut;
using mitt::core::Supervisor;
using mitt::core::SupervisorState;
using mitt::core::SupOut;
using mitt::core::SwcPos;
using mitt::core::WheelOut;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::LogicRig;
using mitt::test::NoMagnet;

// A Supervisor fed hand-made block results, every condition for an arm in place except the edge.
struct SupRig {
  // angle_required false = a vehicle whose steering sensor is not used (Supervisor(bool)).
  explicit SupRig(bool angle_required = true) : sup(angle_required) {
    angle.ok = true;
    rc.ok = true;
    rc.lost = false;
    rc.swc = SwcPos::kManual;
    rc.sticks_centered = true;
    rc.layer_b = LayerB::kOff;
    estop.phase = EstopPhase::kReleased;
    estop.z1 = false;
    wheel.stopped = true;
  }

  SupOut Step(uint32_t dt_us = kTickUs) {
    now_us += dt_us;
    out = sup.Update(angle, wheel, rc, estop, link_up, last, now_us);
    rc.arm_edge = false;  // an edge lasts one tick
    rc.auto_edge = false;
    return out;
  }
  // SwC held at KILL for a tick (in the E-stop phase set now), then KILL -> MANUAL (04 §5.1).
  SupOut ArmEdge() {
    const SwcPos swc = rc.swc;
    rc.swc = SwcPos::kKill;
    rc.kill_frame = true;
    Step();
    rc.swc = swc;
    rc.kill_frame = false;
    rc.arm_edge = true;
    return Step();
  }
  // Armed and in MANUAL_RC.
  void Arm() {
    ArmEdge();
    for (int i = 0; i < 30; ++i) Step();
  }

  Supervisor sup;
  AngleOut angle;
  WheelOut wheel;
  RcOut rc;
  EstopOut estop;
  bool link_up = false;
  FromLastTick last;
  uint64_t now_us = 0;
  SupOut out;
};

void test_boot_state_is_estop_neutral() {
  const Supervisor sup;
  CHECK(sup.state() == SupervisorState::kEstopNeutral);
  CHECK(sup.EstopNeutral());
}

void test_arm_with_every_condition_goes_to_arming() {
  SupRig rig;
  const SupOut out = rig.ArmEdge();
  CHECK(out.arm);
  CHECK(out.state == SupervisorState::kArming);
  CHECK(!rig.sup.EstopNeutral());
}

void test_arming_becomes_manual_rc_after_100_ms() {
  SupRig rig;
  rig.ArmEdge();
  const uint64_t armed_at = rig.now_us;
  while (rig.Step().state == SupervisorState::kArming) {
  }
  CHECK(rig.out.state == SupervisorState::kManualRc);
  CHECK(rig.now_us - armed_at >= 100000u);
  CHECK(rig.now_us - armed_at < 100000u + kTickUs);
  CHECK(!rig.out.arm);  // the arm event was the one tick
  CHECK(!rig.sup.EstopNeutral());
}

void test_arm_needs_every_condition() {
  // 04 §5.1: each condition alone, broken, refuses the arm.
  for (int broken = 0; broken < 11; ++broken) {
    SupRig rig;
    switch (broken) {
      case 0:
        rig.rc.sticks_centered = false;
        break;
      case 1:
        rig.rc.ok = false;
        break;
      case 2:
        rig.angle.ok = false;
        break;  // sensor fault, no c0, reference latch
      case 3:
        rig.estop.phase = EstopPhase::kHoldoff;
        break;
      case 4:
        rig.estop.phase = EstopPhase::kPressed;
        break;
      case 5:
        rig.rc.layer_b = LayerB::kOn;
        break;
      case 6:
        rig.rc.layer_b = LayerB::kUnknown;
        break;
      case 7:
        rig.wheel.stopped = false;
        break;  // A1: still rolling
      case 8:
        rig.estop.z1 = true;
        break;  // Z1
      case 9:   // S1: connected, then lost
        rig.link_up = true;
        rig.Step();
        rig.link_up = false;
        break;
      case 10:
        break;  // no edge at all
    }
    const SupOut out = broken == 10 ? rig.Step() : rig.ArmEdge();
    CHECK(!out.arm);
    CHECK(out.state == SupervisorState::kEstopNeutral);
  }
}

void test_arm_request_is_an_edge_and_never_queued() {
  SupRig rig;
  rig.estop.phase = EstopPhase::kHoldoff;  // the switch is flipped during the hold-off
  rig.ArmEdge();
  rig.estop.phase = EstopPhase::kReleased;
  for (int i = 0; i < 100; ++i) rig.Step();
  CHECK(rig.out.state == SupervisorState::kEstopNeutral);  // the request is gone
  CHECK(rig.ArmEdge().arm);                                // KILL -> MANUAL again
}

// 04 §5.1: a switch raised during the hold-off is a lost request; KILL -> MANUAL again. An edge
// counts only after a KILL frame came in a tick since the E-stop became RELEASED.
void test_arm_edge_counts_only_after_a_kill_frame_since_released() {
  SupRig rig;
  rig.rc.arm_edge = true;  // no KILL seen at all
  CHECK(!rig.Step().arm);
  rig.estop.phase = EstopPhase::kHoldoff;  // KILL held only during the hold-off
  rig.rc.swc = SwcPos::kKill;
  rig.rc.kill_frame = true;
  rig.Step();
  rig.estop.phase = EstopPhase::kReleased;
  rig.rc.swc = SwcPos::kManual;
  rig.rc.kill_frame = false;
  rig.rc.arm_edge = true;
  CHECK(!rig.Step().arm);
  rig.rc.swc = SwcPos::kKill;  // held in RELEASED, then the E-stop is pressed again
  rig.rc.kill_frame = true;
  rig.Step();
  rig.estop.phase = EstopPhase::kPressed;
  rig.Step();
  rig.estop.phase = EstopPhase::kReleased;
  rig.rc.swc = SwcPos::kManual;
  rig.rc.kill_frame = false;
  rig.rc.arm_edge = true;
  CHECK(!rig.Step().arm);
  CHECK(rig.ArmEdge().arm);  // held at KILL in RELEASED, then up
}

void test_estop_neutral_is_false_in_arming_and_driving_states() {
  SupRig rig;
  rig.ArmEdge();
  CHECK(rig.out.state == SupervisorState::kArming);
  CHECK(!rig.sup.EstopNeutral());
  for (int i = 0; i < 30; ++i) rig.Step();
  CHECK(rig.out.state == SupervisorState::kManualRc);
  CHECK(!rig.sup.EstopNeutral());
}

void test_every_stop_condition_goes_straight_to_estop_neutral() {
  // 04 §5.2 stage-3 rows; no CENTERING before stage 4 (06 §8). From ARMING and MANUAL_RC.
  for (int from_arming = 0; from_arming < 2; ++from_arming) {
    for (int cause = 0; cause < 9; ++cause) {
      SupRig rig;
      rig.link_up = true;  // connected, so a lost session can stop it
      if (from_arming) {
        rig.ArmEdge();
      } else {
        rig.Arm();
      }
      switch (cause) {
        case 0:
          rig.estop.phase = EstopPhase::kPressed;
          break;
        case 1:
          rig.estop.phase = EstopPhase::kHoldoff;
          break;
        case 2:
          rig.rc.swc = SwcPos::kKill;
          break;
        case 3:
          rig.rc.ok = false;
          rig.rc.lost = true;
          rig.rc.swc = SwcPos::kUnknown;
          break;
        case 4:
          rig.rc.layer_b = LayerB::kOn;
          break;
        case 5:
          rig.rc.layer_b = LayerB::kUnknown;
          break;
        case 6:
          rig.angle.ok = false;
          break;
        case 7:
          rig.link_up = false;
          break;
        case 8:
          rig.rc.ok = false;
          rig.rc.swc = SwcPos::kUnknown;
          break;  // no fresh frame yet
      }
      const SupOut out = rig.Step();
      CHECK(out.state == SupervisorState::kEstopNeutral);
      CHECK(rig.sup.EstopNeutral());
      CHECK(!out.arm);
    }
  }
}

void test_drop_is_swc_kill_or_the_rc_not_ok() {
  struct Case {
    int cause;
    bool drop;
  };
  const Case cases[] = {{0, true}, {1, true}, {2, false}, {3, false}, {4, false}};
  for (const Case& c : cases) {
    SupRig rig;
    rig.link_up = true;
    rig.Arm();
    switch (c.cause) {
      case 0:
        rig.rc.swc = SwcPos::kKill;
        break;  // the deliberate STOCK path
      case 1:
        rig.rc.ok = false;
        rig.rc.swc = SwcPos::kUnknown;
        break;  // RC lost
      case 2:
        rig.rc.layer_b = LayerB::kOn;
        break;  // software ESTOPs keep the gate
      case 3:
        rig.angle.ok = false;
        break;
      case 4:
        rig.link_up = false;
        break;
    }
    const SupOut out = rig.Step();
    CHECK(out.state == SupervisorState::kEstopNeutral);
    CHECK(out.drop == c.drop);
  }
}

void test_autonomous_cannot_be_reached_without_commands() {
  SupRig rig;
  rig.Arm();
  rig.rc.swc = SwcPos::kAuto;
  rig.rc.auto_edge = true;
  CHECK(rig.Step().state == SupervisorState::kManualRc);  // cmd_fresh is false at stage 3
  for (int i = 0; i < 200; ++i) CHECK(rig.Step().state == SupervisorState::kManualRc);
}

void test_faults_show_the_angle_and_rc_loss_in_every_state() {
  SupRig rig;
  CHECK(rig.Step().faults == 0);
  rig.angle.ok = false;
  CHECK(rig.Step().faults == mitt::core::kFaultEncoder);
  rig.rc.ok = false;
  rig.rc.lost = true;
  CHECK(rig.Step().faults == (mitt::core::kFaultEncoder | mitt::core::kFaultRcLoss));
  rig.angle.ok = true;
  CHECK(rig.Step().faults == mitt::core::kFaultRcLoss);
  rig.rc.lost = false;  // waiting for a fresh frame after a zero: not a loss
  CHECK(rig.Step().faults == 0);
  SupRig driving;
  driving.Arm();
  CHECK(driving.out.faults == 0);
  CHECK((driving.out.faults & mitt::core::kFaultSetpointStale) == 0);  // no commands at stage 3
}

void test_session_never_connected_allows_arm() {
  // S1 default: safety.md §4.4 step 3 runs with the laptop off.
  SupRig rig;
  rig.link_up = false;
  CHECK(rig.ArmEdge().arm);
}

void test_session_lost_stops_and_blocks_arm_until_it_reconnects() {
  SupRig rig;
  rig.link_up = true;
  rig.Arm();
  CHECK(rig.out.state == SupervisorState::kManualRc);
  rig.link_up = false;
  CHECK(rig.Step().state == SupervisorState::kEstopNeutral);
  CHECK(!rig.out.drop);  // the gate stays (04 §5.2)
  for (int i = 0; i < 100; ++i) rig.Step();
  CHECK(!rig.ArmEdge().arm);
  rig.link_up = true;  // reconnected
  rig.Step();
  CHECK(rig.ArmEdge().arm);
}

// A vehicle whose steering sensor is not used (config::kSteerSensorUsed false, team decision
// 2026-12-19): angle_ok neither arms nor stops, the fault bit is still shown, and every other
// arm and stop condition is as before.
void test_unused_steering_sensor_arms_and_runs_without_angle_ok() {
  SupRig rig(/*angle_required=*/false);
  rig.angle.ok = false;
  CHECK(rig.ArmEdge().arm);
  for (int i = 0; i < 30; ++i) rig.Step();
  CHECK(rig.out.state == SupervisorState::kManualRc);  // not a stop condition either
  CHECK(rig.out.faults == mitt::core::kFaultEncoder);  // still reported
  rig.estop.phase = EstopPhase::kPressed;              // the E-stop still stops
  CHECK(rig.Step().state == SupervisorState::kEstopNeutral);
}

void test_unused_steering_sensor_keeps_every_other_arm_condition() {
  for (int broken = 0; broken < 8; ++broken) {
    SupRig rig(/*angle_required=*/false);
    rig.angle.ok = false;
    switch (broken) {
      case 0:
        rig.rc.sticks_centered = false;
        break;
      case 1:
        rig.rc.ok = false;
        break;
      case 2:
        rig.estop.phase = EstopPhase::kHoldoff;
        break;
      case 3:
        rig.estop.phase = EstopPhase::kPressed;
        break;
      case 4:
        rig.rc.layer_b = LayerB::kOn;
        break;
      case 5:
        rig.rc.layer_b = LayerB::kUnknown;
        break;
      case 6:
        rig.wheel.stopped = false;
        break;
      case 7:
        rig.estop.z1 = true;
        break;
    }
    const SupOut out = rig.ArmEdge();
    CHECK(!out.arm);
    CHECK(out.state == SupervisorState::kEstopNeutral);
  }
}

void test_last_tick_gate_does_not_change_stage_3_decisions() {
  // FromLastTick is read from stage 4 on (CENTERING's "gate LOW" reason).
  for (int g = 0; g < 3; ++g) {
    SupRig rig;
    rig.last.gate = static_cast<mitt::core::GateState>(g);
    CHECK(rig.ArmEdge().arm);
    rig.rc.swc = SwcPos::kKill;
    CHECK(rig.Step().state == SupervisorState::kEstopNeutral);
  }
}

// ---- latches through DbwLogic ------------------------------------------------------------------

// Releases the E-stop (20 ms + 1 s) with the RC fine; true if RELEASED.
bool Release(LogicRig& rig) {
  rig.estop_high = true;
  return rig.RunUntil(
      [](const LogicRig& r) { return r.logic.estop_sense().phase() == EstopPhase::kReleased; },
      2000);
}

// KILL, then MANUAL: an arm request.
void FlipToManual(LogicRig& rig) {
  rig.sticks.swc_us = mitt::test::kSwcKillUs;
  rig.Run(50);
  rig.sticks.swc_us = mitt::test::kSwcManualUs;
  rig.Run(150);
}

void test_reference_latch_survives_arm_requests_neutral_and_a_long_estop_cycle() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.Run(300);
  rig.angle = NoMagnet(kC0);  // a magnet fault, then the value back 2 deg away: latched
  rig.Tick();
  rig.angle = Good(mitt::test::RawForDeg(rig.vehicle, kC0, 2.0f));
  rig.Run(300);
  CHECK(rig.logic.angle_check().reference_latched());
  CHECK(Release(rig));
  FlipToManual(rig);  // an arm request: refused (angle_ok false)
  CHECK(rig.state() == SupervisorState::kEstopNeutral);
  rig.estop_high = false;  // a long E-stop cycle
  rig.Run(2500);
  CHECK(Release(rig));
  FlipToManual(rig);
  CHECK(rig.state() == SupervisorState::kEstopNeutral);
  CHECK(rig.logic.angle_check().reference_latched());
  CHECK((rig.out.status.faults & mitt::core::kFaultEncoder) != 0);
}

// The bench case of 2026-12-19 through DbwLogic: no c0 stored, the AS5600 without a usable
// reading, the sensor marked unused. The arm raises the gate; the E-stop takes it LOW in the tick.
void test_unused_steering_sensor_raises_the_gate_without_c0_or_a_reading() {
  mitt::core::VehicleParams v = mitt::test::Vehicle2Like();
  v.steer_sensor_used = false;
  LogicRig rig(v);
  rig.Boot(std::nullopt, /*pin20_high=*/false);
  rig.angle = NoMagnet(kC0);
  rig.Run(300);
  CHECK(Release(rig));
  FlipToManual(rig);
  CHECK(rig.state() == SupervisorState::kManualRc);
  CHECK(rig.out.actuator.gate_pin_high());
  CHECK(rig.out.actuator.steer.us == 1500.0f);  // stage 3: computed with effort 0
  CHECK(rig.out.actuator.drive.us == 1500.0f);
  CHECK((rig.out.status.faults & mitt::core::kFaultEncoder) != 0);
  rig.estop_high = false;
  rig.Tick();
  CHECK(!rig.out.actuator.gate_pin_high());
}

// The same bench case with the sensor required (the default): no arm, the gate stays LOW.
void test_used_steering_sensor_without_a_reading_never_raises_the_gate() {
  LogicRig rig;
  rig.Boot(std::nullopt, /*pin20_high=*/false);
  rig.angle = NoMagnet(kC0);
  rig.Run(300);
  CHECK(Release(rig));
  FlipToManual(rig);
  CHECK(rig.state() == SupervisorState::kEstopNeutral);
  CHECK(!rig.out.actuator.gate_pin_high());
}

void test_z1_survives_arm_requests_and_neutral_and_clears_only_by_a_long_cycle() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/true);  // released at boot: Z1
  rig.Run(1100);
  CHECK(rig.logic.estop_sense().phase() == EstopPhase::kReleased);
  for (int i = 0; i < 3; ++i) {
    FlipToManual(rig);
    CHECK(rig.state() == SupervisorState::kEstopNeutral);
  }
  CHECK(rig.logic.estop_sense().z1());
  rig.estop_high = false;  // a short press does not count
  rig.Run(500);
  CHECK(Release(rig));
  FlipToManual(rig);
  CHECK(rig.state() == SupervisorState::kEstopNeutral);
  rig.estop_high = false;  // a long one does
  rig.Run(2100);
  CHECK(Release(rig));
  CHECK(!rig.logic.estop_sense().z1());
  FlipToManual(rig);
  CHECK(rig.state() == SupervisorState::kManualRc);
}

}  // namespace

int main() {
  RUN_TEST(test_boot_state_is_estop_neutral);
  RUN_TEST(test_arm_with_every_condition_goes_to_arming);
  RUN_TEST(test_arming_becomes_manual_rc_after_100_ms);
  RUN_TEST(test_arm_needs_every_condition);
  RUN_TEST(test_arm_request_is_an_edge_and_never_queued);
  RUN_TEST(test_arm_edge_counts_only_after_a_kill_frame_since_released);
  RUN_TEST(test_estop_neutral_is_false_in_arming_and_driving_states);
  RUN_TEST(test_every_stop_condition_goes_straight_to_estop_neutral);
  RUN_TEST(test_drop_is_swc_kill_or_the_rc_not_ok);
  RUN_TEST(test_autonomous_cannot_be_reached_without_commands);
  RUN_TEST(test_faults_show_the_angle_and_rc_loss_in_every_state);
  RUN_TEST(test_session_never_connected_allows_arm);
  RUN_TEST(test_session_lost_stops_and_blocks_arm_until_it_reconnects);
  RUN_TEST(test_unused_steering_sensor_arms_and_runs_without_angle_ok);
  RUN_TEST(test_unused_steering_sensor_keeps_every_other_arm_condition);
  RUN_TEST(test_last_tick_gate_does_not_change_stage_3_decisions);
  RUN_TEST(test_reference_latch_survives_arm_requests_neutral_and_a_long_estop_cycle);
  RUN_TEST(test_unused_steering_sensor_raises_the_gate_without_c0_or_a_reading);
  RUN_TEST(test_used_steering_sensor_without_a_reading_never_raises_the_gate);
  RUN_TEST(test_z1_survives_arm_requests_and_neutral_and_clears_only_by_a_long_cycle);
  return TestSummary("test_supervisor");
}
