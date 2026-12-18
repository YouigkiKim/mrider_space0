// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// A DbwLogic driven tick by tick as app::Firmware drives it (06 §5.2), for the PC tests: the
// pins, the i-BUS stream and the session are plain fields the test sets between ticks.
//   - Ticks every 4.8 ms. The transmitter sends a frame every 7.7 ms while tx_on; each tick
//     hands over the frames sent since the previous tick.
//   - estop_high is pin 20 (HIGH = released), link_up the session, angle the AS5600 sample
//     (read only when DbwLogic::AngleReadAllowed(), as the app does), wheel_ticks the drive
//     encoder count.
// Header only, like the rest of test/host/sim/.

#pragma once

#include <stdint.h>

#include <optional>

#include "config/mitt_config.h"
#include "core/dbw_logic.h"
#include "core/tick_data.h"
#include "core/types.h"
#include "sim/ibus_frames.h"
#include "sim/vehicle_fixture.h"

namespace mitt::test {

struct LogicRig {
  explicit LogicRig(const core::VehicleParams& v = Vehicle2Like()) : vehicle(v), logic(v) {}

  // Boot steps 5-6 (04 §2): the stored c0 and pin 20 as read at boot.
  void Boot(std::optional<uint16_t> c0 = kC0, bool pin20_high = false) {
    estop_high = pin20_high;
    logic.Begin(core::BootInputs{c0, pin20_high});
  }

  // One tick, dt_us after the previous one.
  const core::TickOutputs& Tick(uint32_t dt_us = config::kTickUs) {
    now_us += dt_us;
    bytes.Clear();
    while (next_frame_us <= now_us) {
      if (tx_on) bytes.Add(MakeIbusFrame(sticks));
      next_frame_us += kIbusFramePeriodUs;
    }
    core::TickInputs in;
    in.now_us = now_us;
    in.dt_us = dt_us < config::kDtMinUs ? config::kDtMinUs
                                        : (dt_us > config::kDtMaxUs ? config::kDtMaxUs : dt_us);
    in.angle = logic.AngleReadAllowed(now_us) ? angle : core::AngleSample::Skipped();
    in.wheel_ticks = wheel_ticks;
    in.estop_high = estop_high;
    in.ibus = bytes.Span();
    in.link_up = link_up;
    out = logic.Update(in);
    return out;
  }

  // Ticks for at least `ms`; the last output.
  const core::TickOutputs& Run(uint32_t ms) {
    const uint64_t end = now_us + uint64_t{ms} * 1000u;
    while (now_us < end) Tick();
    return out;
  }

  // Ticks until `done(*this)` holds, at most `max_ms`; true if it did.
  template <typename Pred>
  bool RunUntil(Pred done, uint32_t max_ms) {
    const uint64_t end = now_us + uint64_t{max_ms} * 1000u;
    while (now_us < end) {
      Tick();
      if (done(*this)) return true;
    }
    return false;
  }

  core::SupervisorState state() const { return logic.state(); }
  core::GateState gate() const { return out.actuator.gate; }
  bool pulses_neutral() const { return out.actuator.steer.neutral && out.actuator.drive.neutral; }

  core::VehicleParams vehicle;
  core::DbwLogic logic;
  uint64_t now_us = 0;
  uint64_t next_frame_us = 0;
  bool tx_on = true;
  RcSticks sticks;  // KILL, sticks centered, Layer A
  bool estop_high = false;
  bool link_up = false;
  core::AngleSample angle = Good(kC0);
  int32_t wheel_ticks = 0;
  IbusBytes bytes;
  core::TickOutputs out;
};

// From boot (c0 stored, E-stop pressed) to MANUAL_RC along the normal path: angle_ok, release
// (20 ms + 1 s hold-off), SwC still at KILL for a moment, then KILL -> MANUAL. True if MANUAL_RC
// was reached.
inline bool BootAndArm(LogicRig& rig) {
  rig.Boot(kC0, /*pin20_high=*/false);
  rig.sticks.swc_us = kSwcKillUs;
  rig.Run(300);  // angle_ok after 200 ms; KILL confirmed
  rig.estop_high = true;
  const bool released = rig.RunUntil(
      [](const LogicRig& r) {
        return r.logic.estop_sense().phase() == core::EstopPhase::kReleased;
      },
      2000);
  // A driver flips after the hold-off. The Supervisor counts an arm edge only after a KILL frame
  // in a tick since RELEASED (04 §5.1): a flip within a frame of RELEASED may have come in the
  // hold-off, so it is dropped. 50 ms at KILL gives several frames, whatever their phase.
  rig.Run(50);
  rig.sticks.swc_us = kSwcManualUs;
  const bool manual = rig.RunUntil(
      [](const LogicRig& r) { return r.state() == core::SupervisorState::kManualRc; }, 500);
  return released && manual;
}

}  // namespace mitt::test
