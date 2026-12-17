// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwNode (04 §9.2): the node's entities and the DbwStatus message.
//   - Its entities are created one per loop pass by uros::Session (CreateStep), each XRCE request
//     within the entity creation timeout Session set (20 ms, 04 §3.2), and destroyed by Session
//     with the destroy timeout already 0.
//   - PublishStatus() publishes best-effort only (a reliable publish waits up to 1000 ms for the
//     agent, 04 §3.2), and only while the session is CONNECTED and its time is synced: nothing
//     goes out before the first sync of a session (04 §9.4).
//   - The stamp is the sample's 64-bit boot time plus the session offset, from core::StampClock,
//     never below the previous status stamp (04 §9.1, 06 §5.1).
//
// STAGE 2 (06 §8): the node and /mitt/dbw/status only. Stage 0's /mitt/dbw/debug topic is gone:
// no new topics (04 §9.3). Its raw values come back as the diagnostic parameters steer_raw and
// steer_c0 if P0 is approved; until then bench as5600_check shows them (06 §8). The command
// subscription, the zero service and /imu/data come with their stages, the executor with the
// first of them.

#pragma once

#include <mitt_msgs/msg/dbw_status.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <stdint.h>

#include "core/link/stamp_clock.h"
#include "core/tick_data.h"

namespace mitt::uros {

class DbwNode {
 public:
  static constexpr uint8_t kCreateSteps = 2;  // the node, the status publisher

  // Boot, once (from Session::Begin()): message memory, the StampClock to stamp with. Not called
  // again when a session is rebuilt.
  void Begin(core::StampClock& stamps);

  // Creation step `step` (0 .. kCreateSteps-1) of a new session; false = failed.
  bool CreateStep(uint8_t step, rclc_support_t& support);

  // Finishes whatever was created. Session has set the destroy timeout to 0 first.
  void Destroy();

  // CONNECTED or not, as Session's state machine says after each step.
  void SetLinkUp(bool up) { link_up_ = up; }

  // Once per tick (06 §5.1). Does nothing unless CONNECTED and synced.
  void PublishStatus(const core::StatusReport& report);

 private:
  core::StampClock* stamps_ = nullptr;
  bool link_up_ = false;

  rcl_node_t node_{};
  rcl_publisher_t status_pub_{};
  bool node_ok_ = false;
  bool status_ok_ = false;

  mitt_msgs__msg__DbwStatus status_msg_{};
};

}  // namespace mitt::uros
