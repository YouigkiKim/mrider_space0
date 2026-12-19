// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwLogic end to end at stage 3 (06 §7 test_scenarios, 06 §8 row 3 "stop and arm path"). The
// pins, the i-BUS stream and the session are driven tick by tick as app::Firmware drives them
// (sim/logic_rig.h); the checks are what the app writes to pin 21 and to pins 2 and 3.
//   - the bench check of 06 §8 row 3, in its order
//   - SwC KILL: the neutral constant, then the gate LOW two PWM periods later (04 §8.2, G2)
//   - RC loss with Layer B off and on; Layer B unknown
//   - software stops keep the gate HIGH: Layer B, an angle fault, a session drop (S1)
//   - boot with the E-stop released: an arm without an E-stop cycle (no driver-zero latch Z1
//     since the team decision of 2026-12-19: the crew checks the power-up)
//   - an arm request is an edge: never queued; a rolling car is not armed (A1)
//   ./test/host/run_host_tests.sh

#include <stdint.h>

#include "check.h"
#include "config/mitt_config.h"
#include "core/calibration/zero_gate.h"
#include "core/dbw_logic.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/ibus_frames.h"
#include "sim/logic_rig.h"
#include "sim/vehicle_fixture.h"

namespace {

using mitt::config::kGateDropAfterNeutralUs;
using mitt::config::kTickUs;
using mitt::core::DbwMode;
using mitt::core::EstopPhase;
using mitt::core::GateState;
using mitt::core::I2cStatus;
using mitt::core::kFaultEncoder;
using mitt::core::kFaultRcLoss;
using mitt::core::Pulse;
using mitt::core::SupervisorState;
using mitt::core::ZeroDecision;
using mitt::core::ZeroReject;
using mitt::test::BootAndArm;
using mitt::test::Failed;
using mitt::test::Good;
using mitt::test::kC0;
using mitt::test::kSwaOffUs;
using mitt::test::kSwaOnUs;
using mitt::test::kSwcKillUs;
using mitt::test::kSwcManualUs;
using mitt::test::LogicRig;
using mitt::test::NoMagnet;

constexpr uint64_t kRcLossUs = uint64_t{mitt::config::kRcLossMs} * 1000u;
constexpr uint64_t kArmingUs = uint64_t{mitt::config::kArmingMs} * 1000u;

bool InState(const LogicRig& r, SupervisorState s) { return r.state() == s; }
bool Neutral(const LogicRig& r) { return InState(r, SupervisorState::kEstopNeutral); }
bool ManualRc(const LogicRig& r) { return InState(r, SupervisorState::kManualRc); }
bool GatePin(const LogicRig& r) { return r.out.actuator.gate_pin_high(); }
bool GatePinLow(const LogicRig& r) { return !GatePin(r); }
EstopPhase Phase(const LogicRig& r) { return r.logic.estop_sense().phase(); }
bool Released(const LogicRig& r) { return Phase(r) == EstopPhase::kReleased; }

// What the driver gets on a pulse line at stage 3: the neutral constant, or a computed 1500 us
// (effort 0; PwmOut turns both into the same duty count).
bool At1500(const Pulse& p) { return p.neutral || p.us == 1500.0f; }
bool Pulses1500(const LogicRig& r) {
  return At1500(r.out.actuator.steer) && At1500(r.out.actuator.drive);
}

// SwC to KILL (confirmed), then to MANUAL: an arm request. Ticks until MANUAL_RC, at most 300 ms;
// true if it got there.
bool KillThenManual(LogicRig& rig) {
  rig.sticks.swc_us = kSwcKillUs;
  rig.Run(50);
  rig.sticks.swc_us = kSwcManualUs;
  return rig.RunUntil(ManualRc, 300);
}

// An E-stop cycle: pressed for `pressed_ms`, then released for 1.1 s (20 ms + the 1 s hold-off).
void EstopCycle(LogicRig& rig, uint32_t pressed_ms) {
  rig.estop_high = false;
  rig.Run(pressed_ms);
  rig.estop_high = true;
  rig.Run(1100);
}

// ---- 06 §8 row 3: the bench check in its order --------------------------------------------------

// "With the E-stop held for more than 2 s, zero (with rejections) -> release ->
// SwC KILL -> MANUAL raises the gate, the pulses stay 1500 -> pressing the E-stop gives LOW in
// the same tick."
void test_bench_order_zero_while_pressed_release_arm_then_estop_low_in_the_same_tick() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/true);  // the bench powers up with the E-stop released
  rig.Run(1100);
  CHECK(Released(rig));
  CHECK(rig.logic.CheckZeroRequest().reason == ZeroReject::kNotPressed);

  // 1. Pressed and held. Rejected while not still for 0.5 s, and without a reading.
  rig.estop_high = false;
  rig.Tick();
  const uint64_t pressed_at = rig.now_us;
  CHECK(Phase(rig) == EstopPhase::kPressed);
  CHECK(!GatePin(rig));
  rig.Run(200);
  CHECK(rig.logic.CheckZeroRequest().reason == ZeroReject::kNotStable);
  rig.angle = NoMagnet(kC0);
  rig.Tick();
  CHECK(rig.logic.CheckZeroRequest().reason == ZeroReject::kNoReading);
  const uint16_t straight = kC0 + 4;  // straight ahead set by hand: 0.35 deg from the old c0
  rig.angle = Good(straight);
  rig.Run(480);
  CHECK(rig.logic.CheckZeroRequest().reason == ZeroReject::kNotStable);  // 0.5 s from here
  rig.Run(30);
  const ZeroDecision zero = rig.logic.CheckZeroRequest();
  CHECK(zero.ok);
  CHECK(zero.reason == ZeroReject::kNone);
  CHECK(zero.raw == straight);

  // The app saved it; then (06 §5.5) ApplyC0, the tick clock, a fresh RC frame, a time re-sync.
  // The angle is trusted again after 200 ms; the RC is judged from a new frame (not a loss).
  rig.logic.ApplyC0(zero.raw, zero.end_check_ok);
  rig.logic.RequireFreshRcFrame();
  rig.Tick();
  CHECK((rig.out.status.faults & kFaultEncoder) != 0);
  CHECK((rig.out.status.faults & kFaultRcLoss) == 0);
  rig.Run(250);
  CHECK(rig.out.status.faults == 0);
  CHECK(rig.out.status.steering_angle == 0.0f);  // the new zero

  // 2. Released after more than 2 s pressed, with the RC fine.
  while (rig.now_us - pressed_at < 2100000u) rig.Tick();
  rig.estop_high = true;
  CHECK(rig.RunUntil(Released, 1500));
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  CHECK(rig.pulses_neutral());

  // 3. SwC KILL -> MANUAL: pin 21 HIGH in the arm tick; ARMING (mode 0, the neutral constant)
  //    for 100 ms, then MANUAL_RC. The pulses stay 1500 all along, also with the sticks moved
  //    (no controller at stage 3, effort ceilings 0). The flip comes after the hold-off, with
  //    KILL frames in RELEASED before it (04 §5.1: a flip within a frame of RELEASED is dropped).
  rig.Run(50);
  CHECK(!GatePin(rig));
  rig.sticks.swc_us = kSwcManualUs;
  CHECK(rig.RunUntil(GatePin, 100));
  const uint64_t armed_at = rig.now_us;
  CHECK(InState(rig, SupervisorState::kArming));
  CHECK(rig.gate() == GateState::kHigh);
  CHECK(rig.out.status.mode == DbwMode::kEstop);
  CHECK(rig.pulses_neutral());
  bool pulses_1500 = true;
  bool gate_high = true;
  while (!ManualRc(rig) && rig.now_us - armed_at < 2 * kArmingUs) {
    rig.Tick();
    pulses_1500 = pulses_1500 && Pulses1500(rig);
    gate_high = gate_high && GatePin(rig);
  }
  CHECK(ManualRc(rig));
  CHECK(rig.now_us - armed_at >= kArmingUs);
  CHECK(rig.now_us - armed_at < kArmingUs + kTickUs);
  CHECK(rig.out.status.mode == DbwMode::kManualRc);
  CHECK(!rig.out.actuator.steer.neutral);  // computed now: 1500 + 0 x 500
  CHECK(rig.out.actuator.steer.us == 1500.0f);
  CHECK(!rig.out.actuator.drive.neutral);
  CHECK(rig.out.actuator.drive.us == 1500.0f);
  rig.sticks.steer_us = 2000;
  rig.sticks.throttle_us = 2000;
  for (int i = 0; i < 50; ++i) {
    rig.Tick();
    pulses_1500 = pulses_1500 && Pulses1500(rig);
    gate_high = gate_high && GatePin(rig);
  }
  CHECK(pulses_1500);
  CHECK(gate_high);
  CHECK(ManualRc(rig));

  // 4. The E-stop pressed: gate LOW and the neutral constant in the same tick.
  rig.estop_high = false;
  rig.Tick();
  CHECK(!GatePin(rig));
  CHECK(rig.gate() == GateState::kLow);
  CHECK(rig.pulses_neutral());
  CHECK(Neutral(rig));
  CHECK(rig.out.status.mode == DbwMode::kEstop);
}

// ---- SwC KILL and RC loss: the gate drop (04 §8.2, G2 default) ----------------------------------

// SwC KILL -> ESTOP. Pin 21 stays HIGH (DROP) while the neutral constant goes out for two PWM
// periods (40 ms at 50 Hz), then LOW. Stage 3 has no CENTERING, so the neutral starts at the KILL.
// The 40 ms count from the write: the pins of a tick are written after it, so from the next
// tick's time stamp (04 §8.2).
void test_kill_writes_the_neutral_constant_then_the_gate_goes_low_40_ms_later() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  CHECK(!rig.out.actuator.steer.neutral);  // MANUAL_RC: a computed 1500
  rig.sticks.swc_us = kSwcKillUs;
  CHECK(rig.RunUntil(Neutral, 50));
  const uint64_t written_by = rig.now_us + kTickUs;  // the next tick's time stamp
  CHECK(rig.pulses_neutral());
  CHECK(rig.gate() == GateState::kDrop);
  CHECK(GatePin(rig));  // still DBW
  bool neutral_all_along = true;
  while (GatePin(rig) && rig.now_us < written_by + 200000u) {
    rig.Tick();
    neutral_all_along = neutral_all_along && rig.pulses_neutral();
  }
  CHECK(!GatePin(rig));
  CHECK(rig.now_us - written_by >= kGateDropAfterNeutralUs);
  CHECK(rig.now_us - written_by < kGateDropAfterNeutralUs + kTickUs);
  CHECK(neutral_all_along);
  // STOCK. MANUAL again (KILL is confirmed) is a new arm: HIGH again, through ARMING.
  rig.sticks.swc_us = kSwcManualUs;
  CHECK(rig.RunUntil(GatePin, 50));
  CHECK(InState(rig, SupervisorState::kArming));
}

// The E-stop pressed while the gate is dropping: LOW in that tick, without the rest of the 40 ms.
void test_estop_pressed_while_dropping_is_low_in_the_same_tick() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.sticks.swc_us = kSwcKillUs;
  CHECK(rig.RunUntil([](const LogicRig& r) { return r.gate() == GateState::kDrop; }, 50));
  rig.estop_high = false;
  rig.Tick();
  CHECK(!GatePin(rig));
  CHECK(rig.pulses_neutral());
}

// RC lost (no frame for 100 ms) with Layer B off: ESTOP, FAULT_RC_LOSS, DROP, LOW 40 ms after the
// neutral constant began. The transmitter back on does not arm by itself: KILL must be confirmed
// again (safety.md §2 row 3 "TX re-links; explicit re-arm").
void test_rc_loss_with_layer_b_off_stops_then_drops_the_gate_40_ms_later() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.tx_on = false;  // frames stop (receiver failsafe off, 04 §4.2 D2)
  const uint64_t off_at = rig.now_us;
  CHECK(rig.RunUntil(Neutral, 200));
  // The last frame came in the last tick before off_at or the one before.
  CHECK(rig.now_us - off_at + kTickUs >= kRcLossUs);
  CHECK(rig.now_us - off_at <= kRcLossUs + kTickUs);
  CHECK((rig.out.status.faults & kFaultRcLoss) != 0);
  CHECK(rig.pulses_neutral());
  CHECK(rig.gate() == GateState::kDrop);
  const uint64_t written_by = rig.now_us + kTickUs;  // the next tick's time stamp
  CHECK(rig.RunUntil(GatePinLow, 200));
  CHECK(rig.now_us - written_by >= kGateDropAfterNeutralUs);
  CHECK(rig.now_us - written_by < kGateDropAfterNeutralUs + kTickUs);

  rig.tx_on = true;  // back on, SwC still in MANUAL
  rig.Run(300);
  CHECK(rig.out.status.faults == 0);
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  CHECK(KillThenManual(rig));
  CHECK(GatePin(rig));
}

// 04 §8.2: LOW two PWM periods after the neutral constant was WRITTEN. The pins of a tick are
// written after its AS5600 read (04 §3), so a stuck read (stock Wire, up to ~66 ms, 04 §3.2) in
// the first neutral tick must not use up the 40 ms before the neutral reaches the pins.
void test_gate_goes_low_40_ms_after_the_neutral_was_written_even_after_a_stuck_read() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  constexpr uint32_t kStuckReadUs = 66000;
  rig.angle = Failed(I2cStatus::kBusStuck, kStuckReadUs);  // an angle fault: the gate is kept
  rig.Tick();
  CHECK(rig.pulses_neutral());
  CHECK(GatePin(rig));
  const uint64_t written_at = rig.now_us + kStuckReadUs;  // pins 2 and 3 written after the read
  rig.sticks.swc_us = kSwcKillUs;                         // KILL comes in during the stall
  rig.angle = Good(kC0);
  rig.Tick(kStuckReadUs + 200);  // the late tick runs at once (TickClock::Due)
  CHECK(rig.gate() == GateState::kDrop);
  while (GatePin(rig) && rig.now_us - written_at < 200000u) rig.Tick();
  CHECK(!GatePin(rig));
  CHECK(rig.now_us >= written_at + kGateDropAfterNeutralUs);
}

// Layer B on is a software stop: ESTOP and the neutral constant, but the gate stays HIGH, so the
// transmitter drives the MDDS30 directly (04 §8.2 table). An RC loss then drops the gate in the
// tick it is seen: the receiver may keep its last outputs (MS5), only STOCK stops the car.
void test_layer_b_keeps_the_gate_and_an_rc_loss_then_drops_it_in_the_same_tick() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.sticks.swa_us = kSwaOnUs;
  CHECK(rig.RunUntil(Neutral, 50));
  CHECK(rig.pulses_neutral());
  CHECK(rig.gate() == GateState::kHigh);
  rig.sticks.steer_us = 1800;  // the driver steers through Layer B
  rig.Run(500);
  CHECK(rig.gate() == GateState::kHigh);
  CHECK(rig.pulses_neutral());
  rig.tx_on = false;
  CHECK(rig.RunUntil([](const LogicRig& r) { return (r.out.status.faults & kFaultRcLoss) != 0; },
                     200));
  CHECK(!GatePin(rig));
  CHECK(rig.gate() == GateState::kLow);
}

// Layer B on while dropping: LOW in the same tick, without the 40 ms (04 §8.2: the Teensy pulses
// do not reach the MDDS30, there is nothing to wait for). Here SwA and SwC are flipped together.
void test_kill_with_layer_b_on_drops_the_gate_without_the_40_ms() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.sticks.swa_us = kSwaOnUs;
  rig.sticks.swc_us = kSwcKillUs;
  uint64_t neutral_at = 0;
  for (int i = 0; i < 20 && GatePin(rig); ++i) {
    rig.Tick();
    if (neutral_at == 0 && rig.pulses_neutral()) neutral_at = rig.now_us;
  }
  CHECK(!GatePin(rig));
  CHECK(neutral_at != 0);
  CHECK(rig.now_us - neutral_at < kGateDropAfterNeutralUs);
}

// Layer B unknown (no frame yet, or SwA inside the MUX's hysteresis band since boot) counts as on:
// no arm (04 §4.2). Once known, Layer B
// stays known, also through an RC loss, so a drop with Layer B unknown cannot be reached from a
// raised gate; that rule of the arbiter is in test_output, and the Supervisor's "Layer B not off
// -> no arm" in test_supervisor.
void test_layer_b_unknown_keeps_the_gate_low_until_known() {
  LogicRig rig;
  rig.tx_on = false;  // the transmitter off at boot: RC lost, Layer B unknown
  rig.Boot(kC0, /*pin20_high=*/false);
  EstopCycle(rig, 2100);
  CHECK(Released(rig));
  CHECK((rig.out.status.faults & kFaultRcLoss) != 0);
  CHECK(!GatePin(rig));
  CHECK(rig.pulses_neutral());

  rig.sticks.swa_us = 1700;  // inside 1636-1764: frames, but Layer B still unknown
  rig.tx_on = true;
  rig.Run(50);
  rig.sticks.swc_us = kSwcManualUs;
  rig.Run(200);
  CHECK(rig.out.status.faults == 0);
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));

  rig.sticks.swa_us = kSwaOffUs;  // known and off: KILL -> MANUAL arms, no E-stop cycle
  rig.sticks.swc_us = kSwcKillUs;
  rig.Run(100);
  rig.sticks.swc_us = kSwcManualUs;
  CHECK(rig.RunUntil(ManualRc, 300));
  CHECK(GatePin(rig));
}

// ---- software stops keep the gate (04 §8.2, 12 X4) ----------------------------------------------

// An angle fault: ESTOP, the neutral constant and FAULT_ENCODER in the same tick, but the gate
// stays HIGH (Layer B can still steer). Back to angle_ok, the car still waits for an arm. SwC
// KILL then drops the gate at once: the neutral constant has been out for more than 40 ms.
void test_angle_fault_stops_but_keeps_the_gate_high() {
  LogicRig rig;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.angle = NoMagnet(kC0);
  rig.Tick();
  CHECK(Neutral(rig));
  CHECK((rig.out.status.faults & kFaultEncoder) != 0);
  CHECK(rig.pulses_neutral());
  CHECK(rig.gate() == GateState::kHigh);
  rig.Run(500);
  CHECK(rig.gate() == GateState::kHigh);

  rig.angle = Good(kC0);
  rig.Run(300);
  CHECK(rig.out.status.faults == 0);
  CHECK(Neutral(rig));
  CHECK(rig.gate() == GateState::kHigh);

  rig.sticks.swc_us = kSwcKillUs;
  bool saw_drop = false;
  for (int i = 0; i < 20 && GatePin(rig); ++i) {
    rig.Tick();
    saw_drop = saw_drop || rig.gate() == GateState::kDrop;
  }
  CHECK(!GatePin(rig));
  CHECK(!saw_drop);  // LOW in the tick the KILL was confirmed
  rig.sticks.swc_us = kSwcManualUs;
  CHECK(rig.RunUntil(ManualRc, 300));
  CHECK(GatePin(rig));
}

// S1 (04 §5.1, §11 default): never connected since boot -> the arm is allowed (safety.md §4.4
// step 3 runs without a laptop).
void test_arm_without_a_laptop_is_allowed() {
  LogicRig rig;
  rig.link_up = false;
  CHECK(BootAndArm(rig));
  CHECK(GatePin(rig));
  rig.Run(1000);
  CHECK(ManualRc(rig));
}

// S1: connected, then lost -> a software stop in that tick (gate kept, no fault bit) and no arm
// until the session is back (or the board reboots).
void test_session_drop_stops_keeps_the_gate_and_blocks_the_arm_until_it_reconnects() {
  LogicRig rig;
  rig.link_up = true;
  CHECK(BootAndArm(rig));
  rig.Run(200);
  rig.link_up = false;
  rig.Tick();
  CHECK(Neutral(rig));
  CHECK(rig.pulses_neutral());
  CHECK(rig.gate() == GateState::kHigh);
  CHECK(rig.out.status.faults == 0);

  rig.sticks.swc_us = kSwcKillUs;  // KILL: STOCK at once (neutral for more than 40 ms)
  rig.Run(50);
  CHECK(!GatePin(rig));
  rig.sticks.swc_us = kSwcManualUs;
  rig.Run(300);
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));

  rig.link_up = true;
  CHECK(KillThenManual(rig));
  CHECK(GatePin(rig));
}

// ---- arm conditions
// ------------------------------------------------------------------------------

// Boot with the E-stop released (no driver-zero latch, team decision 2026-12-19): after the 1 s
// boot hold-off SwC KILL -> MANUAL arms with no E-stop cycle. The gate is LOW
// until then, and a switch already at MANUAL at boot is no request (no KILL frame seen).
void test_boot_with_the_estop_released_arms_without_an_estop_cycle() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/true);
  rig.Run(900);
  CHECK(Phase(rig) == EstopPhase::kHoldoff);
  CHECK(!GatePin(rig));
  rig.Run(200);
  CHECK(Released(rig));
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  CHECK(rig.pulses_neutral());
  CHECK(KillThenManual(rig));
  CHECK(GatePin(rig));
  CHECK(Pulses1500(rig));
  rig.estop_high = false;  // the E-stop still takes the gate LOW in the tick
  rig.Tick();
  CHECK(!GatePin(rig));

  LogicRig manual;  // SwC at MANUAL from boot: nothing arms by itself
  manual.sticks.swc_us = kSwcManualUs;
  manual.Boot(kC0, /*pin20_high=*/true);
  manual.Run(2000);
  CHECK(Released(manual));
  CHECK(Neutral(manual));
  CHECK(!GatePin(manual));
  CHECK(KillThenManual(manual));
}

// The same boot with the transmitter switched on late: the arm follows once the RC is there.
// With the transmitter off there is no arm at all.
void test_boot_with_the_estop_released_and_the_transmitter_on_late_arms() {
  LogicRig rig;
  rig.tx_on = false;
  rig.Boot(kC0, /*pin20_high=*/true);
  rig.Run(1500);
  CHECK(Released(rig));
  CHECK((rig.out.status.faults & kFaultRcLoss) != 0);
  rig.sticks.swc_us = kSwcManualUs;  // no frames: no request
  rig.Run(300);
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  rig.sticks.swc_us = kSwcKillUs;
  rig.tx_on = true;
  rig.Run(100);
  CHECK(rig.out.status.faults == 0);
  CHECK(KillThenManual(rig));
  CHECK(GatePin(rig));
}

// No driver-zero latch (2026-12-19): a boot with Layer B on and a stick off centre is not judged
// either; the crew checks the power-up. Layer B on refuses the arm, and once SwA is off and the
// sticks are centred SwC KILL -> MANUAL arms with no E-stop cycle.
void test_boot_released_with_layer_b_and_a_stick_off_centre_arms_once_they_are_back() {
  LogicRig rig;
  rig.sticks.swa_us = kSwaOnUs;
  rig.sticks.steer_us = 1800;
  rig.Boot(kC0, /*pin20_high=*/true);
  rig.Run(1100);
  CHECK(Released(rig));
  rig.sticks.swc_us = kSwcManualUs;  // Layer B on: refused
  rig.Run(200);
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));

  rig.sticks.swa_us = kSwaOffUs;
  rig.sticks.steer_us = 1500;
  rig.sticks.swc_us = kSwcKillUs;
  rig.Run(100);
  rig.sticks.swc_us = kSwcManualUs;
  CHECK(rig.RunUntil(ManualRc, 300));
  CHECK(GatePin(rig));
}

// An arm request is an edge of its tick (04 §5.1): KILL -> MANUAL during the hold-off is refused
// and not kept, so the car does not arm by itself when the hold-off ends.
void test_arm_request_during_the_holdoff_is_not_kept() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.Run(300);
  rig.estop_high = true;
  rig.Run(500);
  CHECK(Phase(rig) == EstopPhase::kHoldoff);
  rig.sticks.swc_us = kSwcManualUs;
  rig.Run(1000);
  CHECK(Released(rig));
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  CHECK(KillThenManual(rig));
}

// 04 §5.1: a switch raised during the hold-off is a lost request, also when the 2-frame
// confirmation of a flip seen in the hold-off ends after RELEASED: across bad frames (`how` 0),
// a frame gap shorter than the RC loss time (1), or one long loop pass (2).
bool ArmsFromAFlipSeenInTheHoldoff(int how) {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.Run(2500);  // pressed, SwC KILL
  rig.estop_high = true;
  CHECK(rig.RunUntil([](const LogicRig& r) { return Phase(r) == EstopPhase::kHoldoff; }, 100));
  const uint64_t holdoff_at = rig.now_us;
  const uint64_t released_at = holdoff_at + uint64_t{mitt::config::kEstopHoldoffMs} * 1000u;
  const uint64_t lead_us = how == 2 ? 25000 : 60000;  // the flip, this long before RELEASED
  while (rig.now_us + lead_us < released_at) rig.Tick();
  rig.sticks.swc_us = kSwcManualUs;
  if (how == 2) {
    rig.Tick(40000);  // one 40 ms loop pass over RELEASED (ESTOP-NEUTRAL: up to ~105 ms, 04 §3.2)
  } else {
    const uint32_t valid = rig.logic.rc_input().valid_frames();
    while (rig.logic.rc_input().valid_frames() == valid) rig.Tick();  // one MANUAL frame
    CHECK(Phase(rig) == EstopPhase::kHoldoff);
    if (how == 0) rig.sticks.steer_us = 2500;  // every frame bad (out of range)
    if (how == 1) rig.tx_on = false;
    CHECK(rig.RunUntil(Released, 100));
    rig.Run(20);
    rig.sticks.steer_us = 1500;
    rig.tx_on = true;
  }
  CHECK(Released(rig));
  rig.Run(200);
  const bool armed = !Neutral(rig) || GatePin(rig);
  CHECK(KillThenManual(rig));  // KILL -> MANUAL again arms
  return armed;
}

void test_arm_flip_seen_in_the_holdoff_is_dropped_on_a_noisy_line() {
  CHECK(!ArmsFromAFlipSeenInTheHoldoff(0));
}

void test_arm_flip_seen_in_the_holdoff_is_dropped_across_a_frame_gap() {
  CHECK(!ArmsFromAFlipSeenInTheHoldoff(1));
}

void test_arm_flip_seen_in_the_holdoff_is_dropped_across_a_long_loop_pass() {
  CHECK(!ArmsFromAFlipSeenInTheHoldoff(2));
}

// A1 (04 §5.1): a car that rolls (more than 1 encoder tick in 200 ms) is not armed.
void test_rolling_car_is_not_armed() {
  LogicRig rig;
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.Run(300);
  rig.estop_high = true;
  rig.Run(1100);
  rig.sticks.swc_us = kSwcManualUs;
  for (int i = 0; i < 40; ++i) {
    rig.wheel_ticks += 1;  // pushed by hand
    rig.Tick();
  }
  CHECK(Neutral(rig));
  CHECK(!GatePin(rig));
  rig.Run(300);  // stopped again, SwC still MANUAL: the request is gone
  CHECK(Neutral(rig));
  CHECK(KillThenManual(rig));
}

}  // namespace

int main() {
  RUN_TEST(test_bench_order_zero_while_pressed_release_arm_then_estop_low_in_the_same_tick);
  RUN_TEST(test_kill_writes_the_neutral_constant_then_the_gate_goes_low_40_ms_later);
  RUN_TEST(test_estop_pressed_while_dropping_is_low_in_the_same_tick);
  RUN_TEST(test_rc_loss_with_layer_b_off_stops_then_drops_the_gate_40_ms_later);
  RUN_TEST(test_gate_goes_low_40_ms_after_the_neutral_was_written_even_after_a_stuck_read);
  RUN_TEST(test_layer_b_keeps_the_gate_and_an_rc_loss_then_drops_it_in_the_same_tick);
  RUN_TEST(test_kill_with_layer_b_on_drops_the_gate_without_the_40_ms);
  RUN_TEST(test_layer_b_unknown_keeps_the_gate_low_until_known);
  RUN_TEST(test_angle_fault_stops_but_keeps_the_gate_high);
  RUN_TEST(test_arm_without_a_laptop_is_allowed);
  RUN_TEST(test_session_drop_stops_keeps_the_gate_and_blocks_the_arm_until_it_reconnects);
  RUN_TEST(test_boot_with_the_estop_released_arms_without_an_estop_cycle);
  RUN_TEST(test_boot_with_the_estop_released_and_the_transmitter_on_late_arms);
  RUN_TEST(test_boot_released_with_layer_b_and_a_stick_off_centre_arms_once_they_are_back);
  RUN_TEST(test_arm_request_during_the_holdoff_is_not_kept);
  RUN_TEST(test_arm_flip_seen_in_the_holdoff_is_dropped_on_a_noisy_line);
  RUN_TEST(test_arm_flip_seen_in_the_holdoff_is_dropped_across_a_frame_gap);
  RUN_TEST(test_arm_flip_seen_in_the_holdoff_is_dropped_across_a_long_loop_pass);
  RUN_TEST(test_rolling_car_is_not_armed);
  return TestSummary("test_scenarios");
}
