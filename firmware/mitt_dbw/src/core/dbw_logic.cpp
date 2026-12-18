// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "core/dbw_logic.h"

#include <stdint.h>

#include <optional>

#include "core/calibration/steer_geometry.h"
#include "core/calibration/zero_gate.h"
#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/supervisor.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::core {

void DbwLogic::Begin(const BootInputs& boot) {
  ApplyC0(boot.c0, /*end_check_ok=*/false);
  estop_.Begin(boot.estop_high);
}

void DbwLogic::ApplyC0(std::optional<uint16_t> c0, bool end_check_ok) {
  geometry_ = ComputeSteerGeometry(vehicle_, c0);
  angle_.Reset(geometry_, end_check_ok);
}

ZeroDecision DbwLogic::CheckZeroRequest() const {
  return zero_gate_.Decide(estop_.phase(), sup_.EstopNeutral(), arbiter_.gate() == GateState::kLow,
                           angle_.reference_latched());
}

TickOutputs DbwLogic::Update(const TickInputs& in) {
  // (2) input judgement, RcInput before EstopSense (04 §1)
  const AngleOut angle = angle_.Update(in.angle, in.now_us, in.dt_us);
  const WheelOut wheel = wheel_.Update(in.wheel_ticks, in.now_us);
  const RcOut rc = rc_.Update(in.ibus, in.now_us);
  const EstopOut estop = estop_.Update(in.estop_high, rc, in.now_us);
  // 06 §5.3 lists this call without AngleCheck's value fault; the end check needs it (zero_gate.h).
  zero_gate_.Update(in.angle, estop.phase, angle.value_fault, in.now_us);

  // (3) the Supervisor sees the previous tick's gate, never this tick's controllers
  const SupOut sup = sup_.Update(angle, wheel, rc, estop, in.link_up, from_last_tick_, in.now_us);

  // (4) no controllers at stage 3: effort 0 in their place (06 §8). Plain numbers rather than
  // empty SteerOut/DriveOut: those types belong to the controller headers (06 §4.3), which come
  // with stages 4-5, and the arbiter needs only the effort. Stages 4-5 replace each constant by
  // st.effort / dr.effort; OutputArbiter does not change.
  constexpr float kSteerEffort = 0.0f;
  constexpr float kDriveEffort = 0.0f;

  // (5) the E-stop phase goes to the arbiter directly (04 §8)
  TickOutputs out;
  out.actuator =
      arbiter_.Update(sup, estop.phase, rc.layer_b, kSteerEffort, kDriveEffort, in.now_us);
  out.status = status_.Build(sup.state, sup.faults, angle, wheel, in);
  from_last_tick_.gate = out.actuator.gate;
  return out;
}

}  // namespace mitt::core
