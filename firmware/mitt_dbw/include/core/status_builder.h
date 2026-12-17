// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// StatusBuilder (04 §9.4): the DbwStatus fields of one tick, as a StatusReport.
//   stamp              this tick's AS5600 sample time (boot time); uros::DbwNode adds the session
//                      offset (06 §5.1)
//   steering_angle     AngleCheck (04 §9.4)
//   steering_setpoint  the loop's target; equal to steering_angle while the loop is off
//   wheel_speed, drive_ticks  WheelSpeed
//   mode               from SupervisorState, converted here and nowhere else; ARMING shows as 0
//   faults             the Supervisor's bits (04 §5.4)
//
// STAGE 2 (06 §8 "same as Stage 0"): there is no Supervisor and no steering loop, so DbwLogic
// passes kEstopNeutral and the angle fault, and the loop is always off. Compared with Stage 0:
// the setpoint is now the measured angle (Stage 0 sent 0); the stamp is the session time of the
// sample, and nothing is published before a session's first sync (Stage 0 sent boot time until
// synced); mode 0 and FAULT_ENCODER = !angle_ok as before. The other fault bits come with the
// blocks that judge them (RC_LOSS stage 3, AT_LIMIT and STALL stages 4-5, SETPOINT_STALE stage
// 5). SteerOut joins Build() with the steering loop (stage 4).

#pragma once

#include <stdint.h>

#include "core/input/angle_check.h"
#include "core/input/wheel_speed.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::core {

class StatusBuilder {
 public:
  StatusReport Build(SupervisorState state, uint16_t faults, const AngleOut& angle,
                     const WheelOut& wheel, const TickInputs& in) const;

  // DbwStatus.mode of a Supervisor state (04 §9.4): ESTOP includes CENTERING and ARMING.
  static DbwMode ToMode(SupervisorState state);
};

}  // namespace mitt::core
