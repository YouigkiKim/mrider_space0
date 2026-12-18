// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "core/input/estop_sense.h"

#include <stdint.h>

#include "config/mitt_config.h"
#include "core/input/rc_input.h"
#include "core/types.h"

namespace mitt::core {
namespace {

constexpr uint64_t Ms(uint32_t ms) { return uint64_t{ms} * 1000u; }

// 04 §4.3 conditions (2) and (3): the pulse the MDDS30 would learn at power-up is not neutral,
// or cannot be known. (2) on the tick's state and on every frame of the tick.
bool ZeroAtRisk(const RcOut& rc) {
  return (rc.layer_b == LayerB::kOn && !rc.sticks_centered) || rc.zero_risk_frame || !rc.ok ||
         rc.layer_b == LayerB::kUnknown;
}

}  // namespace

void EstopSense::Begin(bool pin_high) {
  started_ = false;
  high_run_ = false;
  long_press_ = false;
  tainted_ = false;
  if (pin_high) {
    phase_ = EstopPhase::kHoldoff;
    z1_ = true;  // condition (1): powered up before the firmware wrote any pulse
  } else {
    phase_ = EstopPhase::kPressed;
  }
}

void EstopSense::EnterPressed(uint64_t now_us) {
  phase_ = EstopPhase::kPressed;
  pressed_since_us_ = now_us;
  last_low_us_ = now_us;
  high_run_ = false;
  long_press_ = false;
  tainted_ = false;  // a new cycle
}

EstopOut EstopSense::Update(bool pin_high, const RcOut& rc, uint64_t now_us) {
  if (!started_) {
    started_ = true;
    pressed_since_us_ = now_us;  // a boot PRESSED counts from the first tick, with no LOW yet
    last_low_us_ = now_us;
    holdoff_since_us_ = now_us;  // a boot HOLDOFF counts from the first tick
  }

  const EstopPhase before = phase_;
  if (!pin_high) {
    // LOW: PRESSED at once, from any phase; a LOW in HOLDOFF starts the hold-off over.
    if (phase_ != EstopPhase::kPressed) EnterPressed(now_us);
    last_low_us_ = now_us;
    high_run_ = false;
  } else {
    switch (phase_) {
      case EstopPhase::kPressed:
        if (!high_run_) {
          high_run_ = true;
          high_since_us_ = now_us;
        }
        if (now_us - high_since_us_ >= Ms(config::kEstopHighDebounceMs)) {
          phase_ = EstopPhase::kHoldoff;
          holdoff_since_us_ = now_us;
          long_press_ = last_low_us_ - pressed_since_us_ > Ms(config::kEstopLongPressMs);
        }
        break;
      case EstopPhase::kHoldoff:
        if (now_us - holdoff_since_us_ >= Ms(config::kEstopHoldoffMs)) {
          phase_ = EstopPhase::kReleased;
        }
        break;
      case EstopPhase::kReleased:
        break;
    }
    // The release: HIGH before RELEASED, and the tick it becomes RELEASED.
    if (before != EstopPhase::kReleased) {
      if (ZeroAtRisk(rc)) {
        z1_ = true;  // conditions (2), (3)
        tainted_ = true;
      }
      if (phase_ == EstopPhase::kReleased && long_press_ && !tainted_) {
        z1_ = false;  // a clean long E-stop cycle
      }
    }
  }

  EstopOut out;
  out.phase = phase_;
  out.z1 = z1_;
  return out;
}

}  // namespace mitt::core
