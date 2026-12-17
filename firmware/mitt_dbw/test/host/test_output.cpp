// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Output (04 §8, §2): the default-constructed ActuatorOut is the safe output -- both pulses
// neutral, gate LOW -- and the stage 1-2 DbwLogic returns exactly that on every tick (06 §8).
// OutputArbiter (1000-2000 us, the effort ceiling, the gate order) joins this file in stage 3.
//   ./test/host/run_host_tests.sh

#include <stdint.h>

#include "check.h"
#include "config/mitt_config.h"
#include "core/dbw_logic.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace {

using mitt::core::ActuatorOut;
using mitt::core::DbwLogic;
using mitt::core::GateState;
using mitt::core::Pulse;
using mitt::core::TickInputs;
using mitt::core::TickOutputs;

bool IsSafe(const ActuatorOut& a) {
  return a.steer.neutral && a.drive.neutral && a.gate == GateState::kLow && !a.gate_pin_high();
}

void test_default_pulse_is_neutral_at_1500_us() {
  const Pulse p;
  CHECK(p.neutral);
  CHECK(p.us == mitt::config::kPulseNeutralUs);
  CHECK(p.us == 1500.0f);  // 04 §8.1, the MDDS30 RC neutral
}

void test_default_actuator_out_is_both_pulses_neutral_and_gate_low() {
  const ActuatorOut a;
  CHECK(a.steer.neutral);
  CHECK(a.drive.neutral);
  CHECK(a.gate == GateState::kLow);
  CHECK(!a.gate_pin_high());  // pin 21 LOW = STOCK
  CHECK(IsSafe(a));
}

void test_gate_pin_is_high_in_high_and_drop() {
  ActuatorOut a;
  a.gate = GateState::kHigh;
  CHECK(a.gate_pin_high());
  a.gate = GateState::kDrop;  // still DBW while centering before the drop (04 §8.2)
  CHECK(a.gate_pin_high());
  a.gate = GateState::kLow;
  CHECK(!a.gate_pin_high());
}

void test_default_tick_outputs_are_the_safe_output() {
  const TickOutputs out;
  CHECK(IsSafe(out.actuator));
}

void test_default_tick_inputs_carry_the_nominal_dt() {
  const TickInputs in;
  CHECK(in.now_us == 0);
  CHECK(in.dt_us == mitt::config::kTickUs);
}

void test_stage1_logic_returns_the_safe_output_on_every_tick() {
  // 06 §8: no decision blocks until stage 3, so any input gives the safe output.
  DbwLogic logic;
  bool all_safe = true;
  TickInputs in;
  for (int i = 0; i < 1000; ++i) {
    in.now_us += mitt::config::kTickUs;
    in.dt_us = (i % 3 == 0) ? mitt::config::kDtMinUs : mitt::config::kDtMaxUs;
    if (!IsSafe(logic.Update(in).actuator)) all_safe = false;
  }
  CHECK(all_safe);
  in.now_us = UINT64_MAX;  // past the 2^32 us wrap
  CHECK(IsSafe(logic.Update(in).actuator));
}

void test_stage1_logic_is_always_estop_neutral() {
  // Output neutral with the gate LOW is ESTOP-NEUTRAL, so the session may be created (06 §8).
  DbwLogic logic;
  CHECK(logic.EstopNeutral());
  logic.Update(TickInputs{});
  CHECK(logic.EstopNeutral());
}

}  // namespace

int main() {
  RUN_TEST(test_default_pulse_is_neutral_at_1500_us);
  RUN_TEST(test_default_actuator_out_is_both_pulses_neutral_and_gate_low);
  RUN_TEST(test_gate_pin_is_high_in_high_and_drop);
  RUN_TEST(test_default_tick_outputs_are_the_safe_output);
  RUN_TEST(test_default_tick_inputs_carry_the_nominal_dt);
  RUN_TEST(test_stage1_logic_returns_the_safe_output_on_every_tick);
  RUN_TEST(test_stage1_logic_is_always_estop_neutral);
  return TestSummary("test_output");
}
