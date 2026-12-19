// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwLogic (04 §3 steps 2-5): runs the decision blocks in a fixed order and owns all of them
// (06 §4.1, §5.3). No pins, no micro-ROS: the PC tests call Update() directly.
//
// Order of one tick (06 §5.3):
//   2. input judgement: AngleCheck, WheelSpeed, RcInput, then EstopSense (it reads this tick's
//      RcOut, 04 §1), then ZeroGate (stability window and ends)
//   3. Supervisor, with what it sees of the previous tick (FromLastTick: the gate)
//   4. controllers
//   5. OutputArbiter -- it takes the E-stop phase of this tick directly, not through the state
//      machine, so a LOW sense gives neutral pulses and gate LOW in the same tick (04 §8) --
//      then StatusBuilder.
//
// STAGE 3 (06 §8 "stop and arm path"): the input blocks, the Supervisor and the OutputArbiter
// exist; the controllers do not. So:
//   - step 4 passes effort 0 for steering and drive, and the effort ceilings are 0 (the
//     arbiter's last gate): in MANUAL_RC both pulses are a computed 1500 us;
//   - every ESTOP entry goes straight to ESTOP-NEUTRAL (no CENTERING) and AUTONOMOUS cannot be
//     reached (no CommandFreshness);
//   - the status shows the Supervisor's mode (ARMING as 0) and faults; the setpoint is the
//     measured angle, as while the loop is off (04 §9.4).

#pragma once

#include <stdint.h>

#include <optional>

#include "core/calibration/steer_geometry.h"
#include "core/calibration/zero_gate.h"
#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/output_arbiter.h"
#include "core/status_builder.h"
#include "core/supervisor.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::core {

class DbwLogic {
 public:
  // Stores the vehicle constants only (06 §1 rule 7); Begin() computes from them.
  explicit DbwLogic(const VehicleParams& vehicle)
      : vehicle_(vehicle),
        wheel_(vehicle.meters_per_tick, vehicle.drive_ticks_sign),
        zero_gate_(vehicle),
        sup_(vehicle.steer_sensor_used) {}

  // Boot steps 5-6 (04 §2): the stored c0 -> geometry (no c0 = "not calibrated", angle_ok
  // false), and the E-stop sense as read at boot (HIGH = hold-off with Z1). The Supervisor starts
  // in ESTOP-NEUTRAL with the gate LOW.
  void Begin(const BootInputs& boot);

  // Steps 2-5 (input judgement, Supervisor, control, output decision).
  TickOutputs Update(const TickInputs& in);

  // Step 1 asks before reading the AS5600: false while reads rest after a stuck bus (04 §4.1).
  bool AngleReadAllowed(uint64_t now_us) const { return angle_.ReadAllowed(now_us); }

  // True only in ESTOP-NEUTRAL: the one test for session creation, gain writes and the zero
  // service (06 §5.1).
  bool EstopNeutral() const { return sup_.EstopNeutral(); }

  // The zero service's checks (04 §9.2), between ticks: E-stop PRESSED, ESTOP-NEUTRAL, gate LOW,
  // a reading stable for 0.5 s within 0.2 deg, and the end check when the reference latch is set.
  ZeroDecision CheckZeroRequest() const;

  // The one function that applies a c0 (04 §4.1): at boot and after the zero service saved one.
  // Recomputes the geometry, sets angle_ok false and restarts the 200 ms; end_check_ok = true
  // (a zero that passed the end check) also clears the reference latch.
  void ApplyC0(std::optional<uint16_t> c0, bool end_check_ok);

  // After an EEPROM write (04 §9.2): the RC is judged again only from a new i-BUS frame.
  void RequireFreshRcFrame() { rc_.RequireFreshFrame(); }

  const SteerGeometry& geometry() const { return geometry_; }
  const AngleCheck& angle_check() const { return angle_; }
  const RcInput& rc_input() const { return rc_; }
  const EstopSense& estop_sense() const { return estop_; }
  SupervisorState state() const { return sup_.state(); }
  GateState gate() const { return arbiter_.gate(); }

 private:
  const VehicleParams vehicle_;
  SteerGeometry geometry_;
  AngleCheck angle_;
  WheelSpeed wheel_;
  RcInput rc_;
  EstopSense estop_;
  ZeroGate zero_gate_;
  Supervisor sup_;
  OutputArbiter arbiter_;
  StatusBuilder status_;
  FromLastTick from_last_tick_;
};

}  // namespace mitt::core
