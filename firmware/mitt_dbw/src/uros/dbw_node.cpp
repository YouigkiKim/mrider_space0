// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "uros/dbw_node.h"

#include <mitt_msgs/msg/dbw_status.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <stdint.h>

#include "config/mitt_config.h"
#include "core/link/stamp_clock.h"
#include "core/tick_data.h"
#include "core/types.h"

namespace mitt::uros {
namespace {

// Drops a result on purpose. GCC ignores a (void) cast on a warn_unused_result call; passing the
// value on does not (06 §8.1). One per .cpp: src/ holds no headers (06 §1 rule 1).
template <typename T>
void Ignore(T /*result*/) {}

template <typename A, typename B>
constexpr bool Same(A a, B b) {
  return static_cast<int>(a) == static_cast<int>(b);
}

// The firmware's numbers must be the .msg constants, or the laptop reads another mode or fault
// (04 §9.4, 06 §4.3).
static_assert(Same(mitt_msgs__msg__DbwStatus__MODE_ESTOP, core::DbwMode::kEstop), "MODE_ESTOP");
static_assert(Same(mitt_msgs__msg__DbwStatus__MODE_MANUAL_RC, core::DbwMode::kManualRc),
              "MODE_MANUAL_RC");
static_assert(Same(mitt_msgs__msg__DbwStatus__MODE_AUTONOMOUS, core::DbwMode::kAutonomous),
              "MODE_AUTONOMOUS");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_ENCODER, core::kFaultEncoder), "FAULT_ENCODER");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_SETPOINT_STALE, core::kFaultSetpointStale),
              "FAULT_SETPOINT_STALE");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_AT_LIMIT, core::kFaultAtLimit),
              "FAULT_AT_LIMIT");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_STALL, core::kFaultStall), "FAULT_STALL");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_RC_LOSS, core::kFaultRcLoss), "FAULT_RC_LOSS");
static_assert(Same(mitt_msgs__msg__DbwStatus__FAULT_OVER_CURRENT, core::kFaultOverCurrent),
              "FAULT_OVER_CURRENT");

constexpr int64_t kNsPerS = 1000000000;

void ToTime(int64_t ns, builtin_interfaces__msg__Time* t) {
  if (ns < 0) ns = 0;  // not a session time; cannot happen once synced
  t->sec = static_cast<int32_t>(ns / kNsPerS);
  t->nanosec = static_cast<uint32_t>(ns % kNsPerS);
}

}  // namespace

void DbwNode::Begin(core::StampClock& stamps) {
  stamps_ = &stamps;
  status_msg_ = mitt_msgs__msg__DbwStatus{};  // plain fields only: all zero is a valid message
}

bool DbwNode::CreateStep(uint8_t step, rclc_support_t& support) {
  switch (step) {
    case 0:
      node_ok_ = rclc_node_init_default(&node_, config::kNodeName, "", &support) == RCL_RET_OK;
      return node_ok_;
    case 1:
      status_ok_ = rclc_publisher_init_best_effort(
                       &status_pub_, &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(mitt_msgs, msg, DbwStatus),
                       config::kTopicStatus) == RCL_RET_OK;
      return status_ok_;
    default:
      return false;
  }
}

void DbwNode::Destroy() {
  if (status_ok_) Ignore(rcl_publisher_fini(&status_pub_, &node_));
  if (node_ok_) Ignore(rcl_node_fini(&node_));
  status_ok_ = false;
  node_ok_ = false;
  link_up_ = false;
}

void DbwNode::PublishStatus(const core::StatusReport& report) {
  if (!link_up_ || !status_ok_ || stamps_ == nullptr || !stamps_->synced()) return;
  ToTime(stamps_->Stamp(core::StampTopic::kStatus, report.stamp_us), &status_msg_.stamp);
  status_msg_.steering_angle = report.steering_angle;
  status_msg_.steering_setpoint = report.steering_setpoint;
  status_msg_.wheel_speed = report.wheel_speed;
  status_msg_.drive_ticks = report.drive_ticks;
  status_msg_.mode = static_cast<uint8_t>(report.mode);
  status_msg_.faults = report.faults;
  Ignore(rcl_publish(&status_pub_, &status_msg_, nullptr));  // best-effort: never waits
}

}  // namespace mitt::uros
