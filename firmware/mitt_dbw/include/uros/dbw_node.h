// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// DbwNode (04 §9.2): the node's entities, the DbwStatus and Imu messages and the zero service.
//   - Its entities are created one per loop pass by uros::Session (CreateStep), each XRCE request
//     within the entity creation timeout Session set (20 ms, 04 §3.2), and destroyed by Session
//     with the destroy timeout already 0.
//   - PublishStatus() and PublishImu() publish best-effort only (a reliable publish waits up to
//     1000 ms for the agent, 04 §3.2), and only while the session is CONNECTED and its time is
//     synced: nothing goes out before the first sync of a session (04 §9.4).
//   - The stamp is the sample's 64-bit boot time plus the session offset, from core::StampClock,
//     never below the previous stamp of the same topic (04 §9.1, 06 §5.1).
//   - /imu/data, sensor_msgs/Imu (04 §10, 04-firmware.md "Bring up the IMU"): frame_id
//     "imu_link" from a member buffer, the covariance diagonals from config (never 0 or -1), both
//     set once in Begin(); no allocation (06 §1 rule 8). One publisher step: three XRCE requests,
//     <= 60 ms, like the status publisher. app::Firmware calls PublishImu() only with a sample
//     core::ImuSequencer released, so an IMU in INIT or FAULT publishes nothing.
//   - Zero service /mitt/dbw/zero_steering, std_srvs/Trigger (04 §9.2): one creation step, a
//     single XRCE request (the replier) within the 20 ms bound. Right after it is created its
//     reply wait goes from the 1000 ms default to config::kServiceReplyTimeoutMs (10 ms): a
//     reliable reply waits for the agent's acknowledgement, and 1000 ms would reach the 250 ms
//     watchdog (04 §3.2). If that setting fails, the step fails and the session is rebuilt.
//     The callback runs inside the executor spin (Session, CONNECTED only). It decides nothing:
//     it calls ZeroHandler::OnZeroRequest() (app::Firmware: checks, EEPROM write, read-back,
//     06 §5.5) and copies the reply into the response. Request, response and reply text are
//     members (static storage inside app::Firmware), filled without allocation (06 §1 rule 8).
//
// STAGE 3 + IMU (06 §8): the node, /mitt/dbw/status, /imu/data and the zero service; one executor
// handle (publishers need none). Stage 0's /mitt/dbw/debug topic is gone: no new topics
// (04 §9.3). The command subscription comes with stage 5; the executor grows to 7 handles with the
// parameter server (stage 4) and the subscription (06 §5.5, §8).

#pragma once

#include <mitt_msgs/msg/dbw_status.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/imu.h>
#include <std_srvs/srv/trigger.h>
#include <stddef.h>
#include <stdint.h>

#include "core/link/stamp_clock.h"
#include "core/tick_data.h"
#include "uros/handlers.h"

namespace mitt::uros {

class DbwNode {
 public:
  // The node, the status publisher, the IMU publisher, the zero service.
  static constexpr uint8_t kCreateSteps = 4;
  static constexpr size_t kExecutorHandles = 1;  // the zero service
  // "rejected: " plus a core::ToText() reason (< 80 characters), or the saved c0 line.
  static constexpr size_t kZeroTextBytes = 96;
  // /imu/data header.frame_id, config::kImuFrameId and its NUL (checked in dbw_node.cpp).
  static constexpr size_t kImuFrameBytes = 16;

  // Stores the reference only (06 §1 rule 7); app::Firmware implements the handler.
  explicit DbwNode(ZeroHandler& handler) : handler_(handler) {}

  // Boot, once (from Session::Begin()): message memory, the StampClock to stamp with. Not called
  // again when a session is rebuilt.
  void Begin(core::StampClock& stamps);

  // Creation step `step` (0 .. kCreateSteps-1) of a new session; false = failed.
  bool CreateStep(uint8_t step, rclc_support_t& support);

  // Adds this node's kExecutorHandles handles to Session's executor (its last creation step);
  // false = failed. The callbacks get `this` as their context: no global state.
  bool AddToExecutor(rclc_executor_t& executor);

  // Finishes whatever was created, in reverse order. Session has set the destroy timeout to 0
  // and finished the executor first.
  void Destroy();

  // CONNECTED or not, as Session's state machine says after each step.
  void SetLinkUp(bool up) { link_up_ = up; }

  // Once per tick (06 §5.1). Does nothing unless CONNECTED and synced.
  void PublishStatus(const core::StatusReport& report);

  // Once per sample hal::ImuReader released (04 §10). Does nothing unless CONNECTED and synced.
  void PublishImu(const core::ImuSample& sample);

 private:
  // rclc service callback with context (rclc_service_callback_with_context_t).
  static void OnZero(const void* request, void* response, void* context);
  void FillZeroResponse(const ZeroReply& reply, std_srvs__srv__Trigger_Response& response);

  ZeroHandler& handler_;  // app::Firmware
  core::StampClock* stamps_ = nullptr;
  bool link_up_ = false;

  rcl_node_t node_{};
  rcl_publisher_t status_pub_{};
  rcl_publisher_t imu_pub_{};
  rcl_service_t zero_srv_{};
  bool node_ok_ = false;
  bool status_ok_ = false;
  bool imu_ok_ = false;
  bool zero_ok_ = false;

  mitt_msgs__msg__DbwStatus status_msg_{};
  sensor_msgs__msg__Imu imu_msg_{};
  char imu_frame_[kImuFrameBytes] = {};  // imu_msg_.header.frame_id points here
  std_srvs__srv__Trigger_Request zero_req_{};
  std_srvs__srv__Trigger_Response zero_res_{};
  char zero_text_[kZeroTextBytes] = {};  // the response message points here
};

}  // namespace mitt::uros
