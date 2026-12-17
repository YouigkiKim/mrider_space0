// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "core/dbw_logic.h"

#include <stdint.h>

#include <optional>

#include "core/calibration/steer_geometry.h"
#include "core/input/angle_check.h"
#include "core/input/wheel_speed.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::core {

void DbwLogic::Begin(const BootInputs& boot) { ApplyC0(boot.c0, /*end_check_ok=*/false); }

void DbwLogic::ApplyC0(std::optional<uint16_t> c0, bool end_check_ok) {
  geometry_ = ComputeSteerGeometry(vehicle_, c0);
  angle_.Reset(geometry_, end_check_ok);
}

TickOutputs DbwLogic::Update(const TickInputs& in) {
  // (2) input judgement
  const AngleOut angle = angle_.Update(in.angle, in.now_us, in.dt_us);
  const WheelOut wheel = wheel_.Update(in.wheel_ticks, in.now_us);

  // (3) no Supervisor until stage 3. Its state would be ESTOP-NEUTRAL (see the header), and of
  // its fault bits (04 §5.4) only the angle is judged so far.
  const SupervisorState state = SupervisorState::kEstopNeutral;
  const uint16_t faults = angle.ok ? 0 : kFaultEncoder;

  // (4) no controllers. (5) the default actuator output is the safe output (06 §8).
  TickOutputs out;
  out.status = status_.Build(state, faults, angle, wheel, in);
  return out;
}

}  // namespace mitt::core
