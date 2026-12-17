// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Firmware: owns every object and calls them in the order of 04 (06 §4.1):
//   Setup() = 04 §2 boot, Loop() = 04 §3 one loop pass, Tick() = 04 §3 steps 1-7.
// The only global object of ours (src/main.cpp). Its constructor only stores values; hardware is
// touched in Setup() (06 §1 rule 7). One exception: the QuadEncoder inside DriveEncoder (see
// hal/drive_encoder.h).
//
// STAGE 2 (06 §8 "same as Stage 0"): it reads the AS5600 and the drive encoder every tick,
// judges them (core::DbwLogic: AngleCheck, WheelSpeed, StatusBuilder) and publishes
// /mitt/dbw/status over micro-ROS in ROS domain 10 + N. The output is still the safe output: both
// pulses neutral, gate LOW. RC, E-stop sense, the zero service, parameters, commands and the IMU
// join in later stages (06 §8 rules between stages).

#pragma once

#include <stdint.h>

#include "core/dbw_logic.h"
#include "core/tick_clock.h"
#include "core/tick_data.h"
#include "hal/as5600.h"
#include "hal/c0_store.h"
#include "hal/drive_encoder.h"
#include "hal/gpio.h"
#include "hal/i2c_bus.h"
#include "hal/pwm_out.h"
#include "hal/watchdog.h"
#include "uros/dbw_node.h"
#include "uros/session.h"

namespace mitt::app {

class Firmware final {
 public:
  Firmware();  // stores values only; the vehicle constants come from config/vehicle_config.h

  void Setup();  // 04 §2
  void Loop();   // 04 §3

 private:
  void Tick(uint64_t now_us);  // 04 §3 steps 1-7

  core::TickClock tick_clock_;
  core::DbwLogic logic_;
  core::TickOutputs out_;  // this tick's result; the status is published after the session step

  hal::Watchdog watchdog_;
  hal::PwmOut pwm_;
  hal::RelayGate relay_gate_;
  hal::StatusLed led_;
  hal::I2cBus angle_bus_;  // Wire, pins 18 and 19
  hal::As5600 as5600_;
  hal::DriveEncoder encoder_;
  hal::C0Store c0_store_;

  uros::DbwNode node_;
  uros::Session session_;  // after node_: it keeps a reference to it
};

}  // namespace mitt::app
