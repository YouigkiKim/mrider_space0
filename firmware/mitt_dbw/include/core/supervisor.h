// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Supervisor (04 §5): the state machine ESTOP (CENTERING, NEUTRAL) -> ARMING -> MANUAL_RC ->
// AUTONOMOUS, the fault bits, and the one test the session, the gain writes and the zero service
// use: EstopNeutral() (06 §5.1).
//
//   arm, ESTOP -> ARMING: SwC KILL -> MANUAL this tick (an edge: never queued, so a request
//     during the hold-off or any other refusal is gone), and all of: sticks centered, rc_ok,
//     angle_ok (only with a used steering sensor, see Supervisor(bool)), E-stop sense RELEASED,
//     Layer B off, vehicle stopped (A1), session condition (S1), no latched fault.
//     The edge counts only if a frame of an earlier tick showed SwC at KILL after the E-stop
//     became RELEASED (RcOut::kill_frame): a switch raised during the hold-off is a lost
//     request, and the driver goes back to KILL and up again (04 §5.1, 04-firmware.md §4.3
//     rule 3 "ignored, not queued"). The 2-frame confirmation of a flip first seen in the
//     hold-off can end after RELEASED: about one frame period on a clean line, up to the 100 ms
//     RC loss time across bad frames, a frame gap or a long loop pass. 04 does not say whether
//     the request is the first frame of the flip or its confirmation; read on the stopped side:
//     a flip with no KILL frame between RELEASED and it counts as one made in the hold-off.
//   ARMING -> MANUAL_RC: 100 ms after the arm (relay contacts settle; mode still shows 0).
//   MANUAL_RC -> AUTONOMOUS: SwC MANUAL -> AUTO this tick and cmd_fresh.
//   AUTONOMOUS -> MANUAL_RC: SwC MANUAL, or a stick override.
//   ARMING, MANUAL_RC, AUTONOMOUS -> ESTOP on a stop condition (04 §5.2): E-stop sense not
//     RELEASED, SwC KILL, RC lost or not ok, Layer B not off, angle_ok false (only with a used
//     steering sensor), session lost (connected since boot, then not connected).
// Defaults of the pending decisions (04 §11), as 04 §5.1 states them:
//   S1: never connected since boot -> arm allowed (safety.md §4.4 step 3 runs without a laptop);
//       connected, then lost -> a stop condition and no arm until it reconnects or the board
//       reboots.
//   A1: stopped = net drive motion <= 1 tick in 200 ms (WheelOut::stopped, 04 §7).
//   Z1: taken out (team decision 2026-12-19): no driver-zero latch blocks the arm; the crew
//       checks the power-up (EstopSense header).
// Layer B "unknown" counts as on (no arm, a stop condition): the MUX state cannot be told, and
// the gate rule treats unknown like on too (04 §8.2).
//
// The gate (04 §8.2) is the OutputArbiter's. The Supervisor reports two events for it: `arm`
// (an accepted arm raises the gate, or cancels a drop) and `drop` (SwC KILL or the RC not ok).
// Software stop conditions leave the gate as it is.
//
// STAGE 3 (06 §8): no steering or drive controller and no CommandFreshness yet, so
//   - every ESTOP entry goes straight to ESTOP-NEUTRAL; CENTERING comes with the steering loop
//     (stage 4), and with it the use of FromLastTick (the CHOOSE step's "gate LOW", the
//     controllers' events);
//   - cmd_fresh is false, so AUTONOMOUS cannot be reached (its rules are written, unreachable);
//   - the faults judged are FAULT_ENCODER (angle_ok false) and FAULT_RC_LOSS (RcOut::lost);
//     FAULT_SETPOINT_STALE stays off until CommandFreshness exists (stage 5);
//   - there is no latched fault: the drive watches (stage 5) and the steering runaway (stage 4)
//     come with their controllers.
//
// Latch rows of 06 §4.4: "drive watches 1-4" and "steering runaway" will be owned here (stages
// 4-5), cleared by a reboot only. None exists at stage 3.

#pragma once

#include <stdint.h>

#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/types.h"

namespace mitt::core {

// What step 3 of a tick sees of the previous tick (04 §3 "the order of 3 and 4", 06 §5.3): the
// gate written then. The steering and drive reports join with their controllers (stages 4-5).
struct FromLastTick {
  GateState gate = GateState::kLow;
};

struct SupOut {
  SupervisorState state = SupervisorState::kEstopNeutral;
  uint16_t faults = 0;  // FaultBits (04 §5.4)
  bool arm = false;     // an arm was accepted this tick (ESTOP -> ARMING): the gate goes HIGH
  bool drop = false;    // SwC KILL or the RC not ok: the gate drops (04 §8.2)
};

class Supervisor {
 public:
  Supervisor() = default;
  // angle_required false = the vehicle's steering sensor is not used (VehicleParams::
  // steer_sensor_used, config::kSteerSensorUsed, team decision 2026-12-19): angle_ok is then
  // neither an arm condition nor a stop condition, unlike 04 §5.1 and §5.2. FAULT_ENCODER is
  // still reported.
  explicit Supervisor(bool angle_required) : angle_required_(angle_required) {}

  // One tick, step 3. link_up = the micro-ROS session is connected now. `last` is not read at
  // stage 3 (see above).
  SupOut Update(const AngleOut& angle, const WheelOut& wheel, const RcOut& rc,
                const EstopOut& estop, bool link_up, const FromLastTick& last, uint64_t now_us);

  SupervisorState state() const { return state_; }

  // True only in ESTOP-NEUTRAL: not in CENTERING, ARMING or a driving state (06 §5.1).
  bool EstopNeutral() const { return state_ == SupervisorState::kEstopNeutral; }

 private:
  bool angle_required_ = true;  // see Supervisor(bool)
  SupervisorState state_ = SupervisorState::kEstopNeutral;  // boot = ESTOP (04 §2 step 6)
  uint64_t arming_since_us_ = 0;
  bool ever_connected_ = false;  // S1
  // A KILL frame (RcOut::kill_frame) came in a tick since the E-stop became RELEASED; cleared
  // whenever it is not RELEASED. An arm edge counts only after it (see above).
  bool kill_seen_released_ = false;
};

}  // namespace mitt::core
