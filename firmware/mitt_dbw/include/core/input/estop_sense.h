// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// EstopSense (04 §4.3): pin 20 -> PRESSED / HOLDOFF / RELEASED, and the driver-zero suspicion.
//
//   boot, pin HIGH -> HOLDOFF, with Z1 set     boot, pin LOW -> PRESSED
//   PRESSED  -> HOLDOFF   HIGH has lasted 20 ms (only the HIGH side is debounced)
//   HOLDOFF  -> PRESSED   LOW (the hold-off starts over: relay board bounce record)
//   HOLDOFF  -> RELEASED  1 s after HOLDOFF began, HIGH all along
//   RELEASED -> PRESSED   LOW, in the same tick, no debounce
// LOW is a level: it applies in every state and every tick. The phase goes straight to the
// OutputArbiter (neutral pulses, gate LOW in the same tick) and to the Supervisor.
//
// Latch row of 06 §4.4: "driver zero suspicion (Z1)" is owned here. Only a long E-stop cycle
// clears it: PRESSED longer than T_press (2 s), then RELEASED, without a set condition. Arm,
// NEUTRAL and the zero service do not clear it.
//   Set (04 §4.3): (1) the pin is HIGH at boot -- the MDDS30 may have powered up before any
//   pulse; (2) while the E-stop is being released (pin HIGH, phase not yet RELEASED, and the tick
//   it becomes RELEASED) Layer B is on and CH1 or CH2 is outside the deadband; (3) in that time
//   the RC is not ok (lost, or no fresh frame yet) or Layer B is unknown.
//   The MDDS30 learns its neutral from the pulse it sees when it powers up, which is when the pin
//   goes HIGH; while the pin is LOW it has no power, so the conditions are not judged then.
//   A condition seen during the release also spoils the cycle: it cannot clear Z1. Entering
//   PRESSED starts a new cycle.
//   This tick's RcOut is used: RcInput runs before EstopSense (04 §1, 06 §5.3). Condition (2)
//   counts any valid frame of the tick too (RcOut::zero_risk_frame), not only the last one: a
//   late tick carries several frames, and an off-centre stick in an earlier one may be what the
//   MDDS30 learned (the safer reading of "during").
//
// Readings where 04 leaves the detail open (the safer side, so Z1 stays rather than clears):
//   - The press time of a cycle runs from entering PRESSED to the last LOW sample of that
//     PRESSED, so the 20 ms HIGH debounce never counts toward it. HIGH blips shorter than the
//     debounce stay inside PRESSED (release bounce, relay board validation §7).
//   - A LOW during HOLDOFF begins a new PRESSED, and only that press's own time counts.
//   - The hold-off is counted from entering HOLDOFF (not from the first HIGH sample).
//   - At boot the phase times start at the first Update(): BootInputs carries no time.

#pragma once

#include <stdint.h>

#include "core/input/rc_input.h"
#include "core/types.h"

namespace mitt::core {

struct EstopOut {
  EstopPhase phase = EstopPhase::kPressed;
  bool z1 = false;  // driver-zero suspicion: blocks arm (04 §5.1)
};

class EstopSense {
 public:
  // Boot step 6 (04 §2): the pin as read before the first tick.
  void Begin(bool pin_high);

  // One tick: pin 20 now, and this tick's RcInput result.
  EstopOut Update(bool pin_high, const RcOut& rc, uint64_t now_us);

  EstopPhase phase() const { return phase_; }
  bool z1() const { return z1_; }

 private:
  void EnterPressed(uint64_t now_us);

  EstopPhase phase_ = EstopPhase::kPressed;
  bool z1_ = false;
  bool started_ = false;  // the first Update() has run

  uint64_t pressed_since_us_ = 0;  // entering the current PRESSED
  uint64_t last_low_us_ = 0;       // the last LOW sample of the current PRESSED
  bool high_run_ = false;          // HIGH samples since the last LOW (debounce)
  uint64_t high_since_us_ = 0;
  uint64_t holdoff_since_us_ = 0;
  bool long_press_ = false;  // the PRESSED before this HOLDOFF lasted longer than T_press
  bool tainted_ = false;     // a set condition was seen during this cycle's release
};

}  // namespace mitt::core
