// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Values that cross the layers once per tick (06 §1 rule 5, 04 §3 steps 1-7):
//   TickInputs -> core::DbwLogic::Update() -> TickOutputs
// Each field comes with the stage that reads or fills it (06 §8). Stage 1 reads only the clock
// and writes only the safe output.

#pragma once

#include <stdint.h>

#include "config/mitt_config.h"
#include "core/types.h"

namespace mitt::core {

// Step 1: what the tick read. The angle, wheel, E-stop, i-BUS, command and link fields come with
// the stages that read them.
struct TickInputs {
  uint64_t now_us = 0;               // 64-bit time since boot (TickClock::Now)
  uint32_t dt_us = config::kTickUs;  // real time since the previous tick, clamped to 4-50 ms
};

// One pulse line: pin 2 (steering) or pin 3 (drive).
// neutral = true: PwmOut writes its neutral duty constant and does not look at `us`. The driver
// learns the neutral pulse, so it must be the same duty count every time, never computed from
// an effort of zero (04 §8.1).
struct Pulse {
  bool neutral = true;
  float us = config::kPulseNeutralUs;  // used only when !neutral; OutputArbiter keeps it in
                                       // kPulseMinUs..kPulseMaxUs (04 §8.1)
};

// Step 5 result, written in step 6: pin 21 first, then pins 2 and 3 (04 §3).
// The default-constructed value IS the safe output of 04 §2: both pulses neutral, gate LOW.
// A stage without decision blocks (06 §8 stages 1-2) runs on exactly this value.
struct ActuatorOut {
  Pulse steer;
  Pulse drive;
  GateState gate = GateState::kLow;

  // Pin 21: HIGH in kHigh and kDrop (still DBW while centering before the drop, 04 §8.2).
  bool gate_pin_high() const { return gate != GateState::kLow; }
};

// Steps 2-5 result. The status report (DbwStatus fields) comes in stage 2.
struct TickOutputs {
  ActuatorOut actuator;
};

}  // namespace mitt::core
