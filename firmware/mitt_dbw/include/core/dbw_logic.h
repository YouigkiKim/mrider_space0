// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwLogic (04 §3 steps 2-5): runs the decision blocks in a fixed order and owns all of them
// (06 §4.1, §5.3). No pins, no micro-ROS: the PC tests call Update() directly.
//
// STAGE 2 (06 §8 "same as Stage 0"): AngleCheck, WheelSpeed and StatusBuilder. There is no
// Supervisor, no RC, no E-stop sense and no controller yet, so:
//   - the actuator output is always the default TickOutputs value -- both pulses neutral, gate
//     LOW, the safe output of 04 §2 -- until the Supervisor and OutputArbiter arrive (stage 3);
//   - EstopNeutral() is true, because that output is what ESTOP-NEUTRAL means (06 §8);
//   - the status reports SupervisorState::kEstopNeutral (mode 0) and the one fault judged so far,
//     FAULT_ENCODER = !angle_ok, as Stage 0 did.

#pragma once

#include <stdint.h>

#include <optional>

#include "core/calibration/steer_geometry.h"
#include "core/input/angle_check.h"
#include "core/input/wheel_speed.h"
#include "core/status_builder.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::core {

class DbwLogic {
 public:
  // Stores the vehicle constants only (06 §1 rule 7); Begin() computes from them.
  explicit DbwLogic(const VehicleParams& vehicle)
      : vehicle_(vehicle), wheel_(vehicle.meters_per_tick, vehicle.drive_ticks_sign) {}

  // Boot step 5 (04 §2): the stored c0 -> geometry. No c0 = "not calibrated" (angle_ok false).
  void Begin(const BootInputs& boot);

  // Steps 2-5 (input judgement, Supervisor, control, output decision).
  TickOutputs Update(const TickInputs& in);

  // Step 1 asks before reading the AS5600: false while reads rest after a stuck bus (04 §4.1).
  bool AngleReadAllowed(uint64_t now_us) const { return angle_.ReadAllowed(now_us); }

  // True only in ESTOP-NEUTRAL: the one test for session creation, gain writes and the zero
  // service (06 §5.1). Until the Supervisor exists (stage 3) the output is always neutral with
  // the gate LOW, which is what ESTOP-NEUTRAL means, so it is true (06 §8).
  bool EstopNeutral() const { return true; }

  // The one function that applies a c0 (04 §4.1): at boot and, from stage 3, after the zero
  // service saved one. Recomputes the geometry, sets angle_ok false and restarts the 200 ms;
  // end_check_ok = true (a zero that passed the end check) also clears the reference latch.
  void ApplyC0(std::optional<uint16_t> c0, bool end_check_ok);

  const SteerGeometry& geometry() const { return geometry_; }
  const AngleCheck& angle_check() const { return angle_; }

 private:
  const VehicleParams vehicle_;
  SteerGeometry geometry_;
  AngleCheck angle_;
  WheelSpeed wheel_;
  StatusBuilder status_;
};

}  // namespace mitt::core
