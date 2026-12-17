// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// WheelSpeed (04 §7, §9.4): drive encoder count -> drive_ticks, net motion in the 200 ms window,
// wheel speed and "stopped".
//   - drive_ticks: the x4 count since boot with kDriveTicksSign applied, never divided; it wraps
//     like the int32 hardware counter (DbwStatus.drive_ticks).
//   - Speed and decisions use the NET motion in the window: a channel stuck at one level makes
//     +1, -1, +1 ... on the other channel's edges, which must not look like motion (04 §7).
//   - speed = net ticks x meters_per_tick / window time, + = forward.
//   - stopped = net motion <= kDriveStillTicks in the window (also arm condition A1, 04 §5.1).
// The window is the newest stored sample at least kDriveWindowMs old (the oldest one until boot
// has filled it), so the window time is ~200-205 ms of real tick times.

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config/mitt_config.h"

namespace mitt::core {

struct WheelOut {
  float speed_mps = 0.0f;   // + = forward
  int32_t net_ticks = 0;    // net motion in the window, sign applied
  int32_t drive_ticks = 0;  // cumulative, sign applied
  bool stopped = true;      // |net_ticks| <= kDriveStillTicks
};

class WheelSpeed {
 public:
  WheelSpeed(float meters_per_tick, int8_t ticks_sign)
      : meters_per_tick_(meters_per_tick), ticks_sign_(ticks_sign) {}

  // One tick: the raw hardware count read at now_us.
  WheelOut Update(int32_t raw_ticks, uint64_t now_us);

  // Samples kept: every tick of one window and the one before it. Ticks are due every kTickUs
  // and each runs before the next is due (core::TickClock), so a window holds at most
  // ceil(window / period) + 1 of them (04 §3.1); one more for the sample before the window.
  static constexpr size_t kRing =
      (config::kDriveWindowMs * 1000u + config::kTickUs - 1u) / config::kTickUs + 2u;

 private:
  const float meters_per_tick_;
  const int8_t ticks_sign_;

  int32_t ticks_[kRing] = {};
  uint64_t times_us_[kRing] = {};
  size_t head_ = 0;   // where the next sample goes
  size_t count_ = 0;  // samples stored, up to kRing
};

}  // namespace mitt::core
