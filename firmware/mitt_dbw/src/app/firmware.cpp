// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "app/firmware.h"

#include <Arduino.h>  // micros() only: the app layer's one Arduino call (06 §1 rule 3)
#include <stdint.h>

#include "config/mitt_config.h"
#include "config/vehicle_config.h"  // here and in src/uros_echo.cpp only (06 §3)
#include "core/tick_data.h"
#include "core/types.h"
#include "hal/i2c_bus.h"

namespace mitt::app {
namespace {

// The vehicle constants, handed to core as values so core never sees MITT_VEHICLE (06 §3).
core::VehicleParams Vehicle() {
  core::VehicleParams v;
  v.k_deg_per_count = config::kSteerDegPerCount;
  v.raw_left = config::kSteerRawLeft;
  v.raw_right = config::kSteerRawRight;
  v.meters_per_tick = config::kMetersPerTick;
  v.drive_ticks_sign = config::kDriveTicksSign;
  return v;
}

}  // namespace

Firmware::Firmware()
    : logic_(Vehicle()),
      angle_bus_(hal::I2cPort::kWire, config::kAngleI2cHz),
      as5600_(angle_bus_),
      session_(node_, config::kDomainIdBase + config::kVehicle) {}

// 04 §2 boot, in this order (06 §5.4). Nothing here waits: the watchdog runs from step 1 and is
// not fed in Setup(). Serial.begin() is never called: USB serial belongs to micro-ROS, and on
// Teensy it can block for up to 2 s (04 §2).
void Firmware::Setup() {
  watchdog_.Begin();       // (1) first, before any output is driven; reads the reset cause
  pwm_.BeginNeutral();     // (2) pins 2 and 3 at the neutral duty constant, 50 Hz
  relay_gate_.BeginLow();  //     pin 21 LOW (STOCK)
  angle_bus_.Begin();      // (3) inputs: Wire on pins 18 and 19 at 100 kHz,
  encoder_.Begin();        //     QDC on pins 0 and 1. E-stop sense and i-BUS come in stage 3.
  // (4) Wire1 comes with the IMU stage (06 §8).
  logic_.Begin(core::BootInputs{c0_store_.Load()});  // (5) c0 -> geometry; none = not calibrated
  // (6) ESTOP: until the Supervisor exists (stage 3) the output is the safe output anyway.
  led_.Begin();      // pin 13 output, before the first tick toggles it
  session_.Begin();  // transport functions and message memory; connecting is done by Loop()
  // Last: the schedule starts now and the first tick is due one period later, so the boot time
  // is not an overrun and the first feed comes a whole tick after the watchdog was armed.
  tick_clock_.Restart(tick_clock_.Now(micros()));
}

// 04 §3, one loop pass (06 §5.1). The tick runs when it is due; nothing waits for it.
void Firmware::Loop() {
  const uint64_t t0 = tick_clock_.Now(micros());
  const bool ticked = tick_clock_.Due(t0);
  if (ticked) Tick(t0);
  session_.Step(tick_clock_.Now(micros()), logic_.EstopNeutral());  // <= 1 bounded call (§3.2)
  if (ticked) node_.PublishStatus(out_.status);                     // once per tick, ~208 Hz
  // The IMU step joins here (06 §5.1).
  tick_clock_.RecordLoop(tick_clock_.Now(micros()) - t0);  // loop_max_us
}

// 04 §3 steps 1-7 (06 §5.2).
void Firmware::Tick(uint64_t now_us) {
  core::TickInputs in;  // (1) read
  in.now_us = now_us;   //     the AS5600 sample time: the status stamp (04 §9.4)
  in.dt_us = tick_clock_.dt_us();
  in.angle = logic_.AngleReadAllowed(now_us) ? as5600_.Read() : core::AngleSample::Skipped();
  in.wheel_ticks = encoder_.Read();

  out_ = logic_.Update(in);  // (2)-(5): the safe output and the status at this stage

  relay_gate_.Write(out_.actuator.gate_pin_high());      // (6) pin 21 first
  pwm_.Write(out_.actuator.steer, out_.actuator.drive);  //     then pins 2 and 3

  led_.Toggle();     // (7) one toggle per tick: ~104 Hz on pin 13
  watchdog_.Feed();  //     only here, at the end of a complete tick
}

}  // namespace mitt::app
