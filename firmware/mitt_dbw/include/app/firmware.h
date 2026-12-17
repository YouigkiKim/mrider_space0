// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Firmware: owns every object and calls them in the order of 04 (06 §4.1):
//   Setup() = 04 §2 boot, Loop() = 04 §3 one loop pass, Tick() = 04 §3 steps 1-7.
// The only global object of ours (src/main.cpp). Its constructor only stores values; hardware is
// touched in Setup() (06 §1 rule 7).
//
// STAGE 1 (06 §8 "skeleton"): it owns only what this stage builds -- the tick clock, the decision
// code (safe output only), the watchdog, the two pulse lines, the relay gate and the status LED.
// Sensors, RC, E-stop sense and micro-ROS join in later stages (06 §8 rules between stages).

#pragma once

#include <stdint.h>

#include "core/dbw_logic.h"
#include "core/tick_clock.h"
#include "hal/gpio.h"
#include "hal/pwm_out.h"
#include "hal/watchdog.h"

namespace mitt::app {

class Firmware final {
 public:
  void Setup();  // 04 §2
  void Loop();   // 04 §3

 private:
  void Tick(uint64_t now_us);  // 04 §3 steps 1-7

  core::TickClock tick_clock_;
  core::DbwLogic logic_;

  hal::Watchdog watchdog_;
  hal::PwmOut pwm_;
  hal::RelayGate relay_gate_;
  hal::StatusLed led_;
};

}  // namespace mitt::app
