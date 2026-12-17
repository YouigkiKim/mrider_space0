// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// mitt_dbw -- Teensy 4.1 drive-by-wire firmware. Entry point: setup() and loop() hand over to
// app::Firmware, the one global object of ours (06 §1 rule 3). Its constructor runs before
// setup() (Teensy startup.c: global constructors, then main()), so it only stores values.
//
// ONE thread, polled: the tick runs from loop() on the micros() schedule of core::TickClock, not
// from a timer interrupt. The watchdog is fed only at the end of a complete tick (safety.md §2
// row 8), so a hang anywhere stops the feeding.
//
// STAGE 1 (06 §8 "skeleton"): pin 13 toggles once per 4.8 ms tick (~104 Hz), pins 2 and 3 sit at
// the neutral pulse (1500 us, 50 Hz), pin 21 stays LOW (STOCK), the watchdog is fed every tick.
// No sensors, no micro-ROS yet.

// <Arduino.h> directly (06 §1 rule 3): the Teensy core declares setup() and loop() extern "C"
// (cores/teensy4/wiring.h) and its main() calls them by those names. Without the declaration
// they would get C++ names and fail to link.
#include <Arduino.h>

#include "app/firmware.h"

namespace {

mitt::app::Firmware g_firmware;

}  // namespace

void setup() { g_firmware.Setup(); }

void loop() { g_firmware.Loop(); }
