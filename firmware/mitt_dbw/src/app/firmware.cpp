// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "app/firmware.h"

#include <Arduino.h>  // micros() only: the app layer's one Arduino call (06 §1 rule 3)
#include <stdint.h>

#include "core/tick_data.h"

namespace mitt::app {

// 04 §2 boot, in this order (06 §5.4). Nothing here waits: the watchdog runs from step 1 and is
// not fed in Setup(). Serial.begin() is never called: USB serial belongs to micro-ROS, and on
// Teensy it can block for up to 2 s (04 §2).
void Firmware::Setup() {
  watchdog_.Begin();       // (1) first, before any output is driven; reads the reset cause
  pwm_.BeginNeutral();     // (2) pins 2 and 3 at the neutral duty constant, 50 Hz
  relay_gate_.BeginLow();  //     pin 21 LOW (STOCK)
  // (3) inputs, (4) Wire1, (5) c0 and (6) ESTOP come with their stages (06 §8).
  led_.Begin();  // pin 13 output, before the first tick toggles it
  // Last: the schedule starts now and the first tick is due one period later, so the boot time
  // is not an overrun and the first feed comes a whole tick after the watchdog was armed.
  tick_clock_.Restart(tick_clock_.Now(micros()));
}

// 04 §3, one loop pass (06 §5.1). The tick runs when it is due; nothing waits for it.
void Firmware::Loop() {
  const uint64_t t0 = tick_clock_.Now(micros());
  const bool ticked = tick_clock_.Due(t0);
  if (ticked) Tick(t0);
  // The micro-ROS step (stage 2) and the IMU step join here (06 §5.1).
  tick_clock_.RecordLoop(tick_clock_.Now(micros()) - t0);  // loop_max_us
}

// 04 §3 steps 1-7 (06 §5.2).
void Firmware::Tick(uint64_t now_us) {
  core::TickInputs in;  // (1) read: only the clock at this stage
  in.now_us = now_us;
  in.dt_us = tick_clock_.dt_us();

  const core::TickOutputs out = logic_.Update(in);  // (2)-(5): the safe output at this stage

  relay_gate_.Write(out.actuator.gate_pin_high());     // (6) pin 21 first
  pwm_.Write(out.actuator.steer, out.actuator.drive);  //     then pins 2 and 3

  led_.Toggle();     // (7) one toggle per tick: ~104 Hz on pin 13
  watchdog_.Feed();  //     only here, at the end of a complete tick
}

}  // namespace mitt::app
