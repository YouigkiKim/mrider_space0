// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Session (04 §9.1, the "micro-ROS connection" block of 04 §1): runs core::SessionFsm against
// micro-ROS. One loop pass = one Step() = at most one blocking call, each bounded (04 §3.2):
//   agent ping                 10 ms while connected. While waiting the timeout is 3 ms, but
//                              with no session the library pings through
//                              uxr_ping_agent_attempts(), which waits the whole timeout again
//                              after a frame that is not the pong: up to ~2 x 3 + 1 ms
//                              (Micro-XRCE-DDS-Client src/c/util/ping.c)
//   XRCE session (step 0)      1 attempt x 20 ms: library build options, microros/colcon.meta
//   entity steps (DbwNode)     20 ms per XRCE request, the entity creation timeout set right
//                              after step 0. rmw sends one request at a time: the node is one
//                              (<= 20 ms), the status publisher three -- topic, publisher,
//                              datawriter -- so its step can wait up to 60 ms (ESTOP-NEUTRAL
//                              only, far under the 250 ms watchdog)
//   first time sync            20 ms, up to 3 passes; periodic time sync 10 ms
//   destroy                    timeout 0: entities and the session are deleted on the
//                              best-effort stream, without waiting for the agent
// Owns the StampClock (06 §4.1): a successful sync hands it the offset session time - boot time.
// The domain ID, 10 + N (software.md §3.4), comes from app through the constructor.
//
// STAGE 2 (06 §8): the entities are DbwNode's node and status publisher. There is nothing to spin
// yet -- no subscription and no service, and rclc_executor_init() refuses zero handles -- so the
// spin step does nothing; the executor comes with the zero service (stage 3).

#pragma once

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <stdint.h>

#include "core/link/session_fsm.h"
#include "core/link/stamp_clock.h"
#include "uros/dbw_node.h"

namespace mitt::uros {

class Session {
 public:
  static constexpr uint8_t kCreateSteps = 1 + DbwNode::kCreateSteps;  // XRCE session + entities

  // Stores the values only (06 §1 rule 7).
  Session(DbwNode& node, uint32_t domain_id)
      : node_(node), domain_id_(domain_id), fsm_(kCreateSteps) {}

  // Boot, once (06 §4.1): registers the USB transport functions (src/uros/transport.cpp) and
  // calls DbwNode::Begin(). No I/O; connecting is Step()'s job.
  void Begin();

  // One loop pass (06 §5.1). estop_neutral = DbwLogic::EstopNeutral(): a creation step runs only
  // in ESTOP-NEUTRAL (04 §3.2).
  void Step(uint64_t now_us, bool estop_neutral);

  bool connected() const { return fsm_.connected(); }
  uint32_t drops() const { return fsm_.drops(); }  // session_drops (04 §9.1)

 private:
  bool Run(core::LinkAction action, uint64_t now_us);  // does it; false = failed
  bool CreateSupport();                                // creation step 0
  bool Sync(int timeout_ms, uint64_t now_us);
  void Destroy();

  DbwNode& node_;
  const uint32_t domain_id_;
  core::SessionFsm fsm_;
  core::StampClock stamps_;
  rcl_allocator_t allocator_{};  // rclc_support_t keeps a pointer to it
  rclc_support_t support_{};
  bool support_ok_ = false;  // support_.context is valid, so Destroy() must finish it
};

}  // namespace mitt::uros
