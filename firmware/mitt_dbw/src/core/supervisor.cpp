// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "core/supervisor.h"

#include <stdint.h>

#include "config/mitt_config.h"
#include "core/input/angle_check.h"
#include "core/input/estop_sense.h"
#include "core/input/rc_input.h"
#include "core/input/wheel_speed.h"
#include "core/types.h"

namespace mitt::core {
namespace {

constexpr uint64_t kArmingUs = uint64_t{config::kArmingMs} * 1000u;

// Stage 3 (06 §8): no CommandFreshness (stage 5) and no latching controller (stages 4-5).
constexpr bool kCmdFresh = false;
constexpr bool kLatchedFault = false;

}  // namespace

SupOut Supervisor::Update(const AngleOut& angle, const WheelOut& wheel, const RcOut& rc,
                          const EstopOut& estop, bool link_up, const FromLastTick& /*last*/,
                          uint64_t now_us) {
  if (link_up) ever_connected_ = true;
  const bool session_lost = ever_connected_ && !link_up;  // S1
  const bool released = estop.phase == EstopPhase::kReleased;
  const bool layer_b_off = rc.layer_b == LayerB::kOff;  // unknown counts as on
  // A KILL frame seen before RELEASED does not count (see kill_seen_released_).
  if (!released) kill_seen_released_ = false;
  // Without a used steering sensor angle_ok neither arms nor stops (Supervisor(bool)).
  const bool angle_ok = angle.ok || !angle_required_;

  // 04 §5.2 (stage 3 rows).
  const bool stop =
      !released || rc.swc == SwcPos::kKill || !rc.ok || !layer_b_off || !angle_ok || session_lost;

  SupOut out;
  switch (state_) {
    case SupervisorState::kEstopCentering:  // never entered at stage 3
    case SupervisorState::kEstopNeutral: {
      // 04 §5.1 arm: an edge of this tick and every condition now; nothing is queued.
      const bool arm = rc.arm_edge && kill_seen_released_ && rc.sticks_centered && rc.ok &&
                       angle_ok && released && layer_b_off && wheel.stopped && !session_lost &&
                       !kLatchedFault && !estop.z1;
      if (arm) {
        state_ = SupervisorState::kArming;
        arming_since_us_ = now_us;
        out.arm = true;
      }
      break;
    }
    case SupervisorState::kArming:
      if (stop) {
        state_ = SupervisorState::kEstopNeutral;
      } else if (now_us - arming_since_us_ >= kArmingUs) {
        state_ = SupervisorState::kManualRc;
      }
      break;
    case SupervisorState::kManualRc:
      if (stop) {
        state_ = SupervisorState::kEstopNeutral;
      } else if (rc.auto_edge && kCmdFresh) {
        state_ = SupervisorState::kAutonomous;
      }
      break;
    case SupervisorState::kAutonomous:
      if (stop || !kCmdFresh) {
        state_ = SupervisorState::kEstopNeutral;
      } else if (rc.swc == SwcPos::kManual || rc.stick_override) {
        state_ = SupervisorState::kManualRc;
      }
      break;
  }

  // After the arm check, so it counts from the next tick (an arm edge has kill_frame false anyway).
  if (released && rc.kill_frame) kill_seen_released_ = true;

  out.state = state_;
  // 04 §5.4, computed apart from the state so ESTOP shows what is wrong now.
  out.faults = static_cast<uint16_t>((angle.ok ? 0u : static_cast<unsigned>(kFaultEncoder)) |
                                     (rc.lost ? static_cast<unsigned>(kFaultRcLoss) : 0u));
  out.drop = rc.swc == SwcPos::kKill || !rc.ok;
  return out;
}

}  // namespace mitt::core
