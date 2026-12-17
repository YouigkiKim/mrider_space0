// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwLogic (04 §3 steps 2-5): runs the decision blocks in a fixed order and owns all of them
// (06 §4.1, §5.3). No pins, no micro-ROS: the PC tests call Update() directly.
//
// STAGE 1 (06 §8 "skeleton"): there are no decision blocks yet. Update() always returns the
// default TickOutputs -- both pulses neutral, gate LOW, the safe output of 04 §2 -- and keeps
// doing so through stage 2, until the Supervisor and OutputArbiter arrive in stage 3
// (06 §8 rules between stages).

#pragma once

#include "core/tick_data.h"

namespace mitt::core {

class DbwLogic {
 public:
  // Steps 2-5 (input judgement, Supervisor, control, output decision).
  TickOutputs Update(const TickInputs& in);

  // True only in ESTOP-NEUTRAL: the one test for session creation, gain writes and the zero
  // service (06 §5.1). Until the Supervisor exists (stage 3) the output is always neutral with
  // the gate LOW, which is what ESTOP-NEUTRAL means, so it is true (06 §8).
  bool EstopNeutral() const { return true; }
};

}  // namespace mitt::core
