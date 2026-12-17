// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Values that cross the layers once per tick (06 §1 rule 5, 04 §3 steps 1-7):
//   TickInputs -> core::DbwLogic::Update() -> TickOutputs
// and once at boot (BootInputs, 04 §2 step 5). Each field comes with the stage that reads or
// fills it (06 §8). Stage 2 reads the AS5600 and the drive encoder and fills the status report;
// the output is still the safe output.

#pragma once

#include <stdint.h>

#include <optional>

#include "config/mitt_config.h"
#include "core/types.h"

namespace mitt::core {

// One AS5600 read (04 §4.1): STATUS and RAW ANGLE in one transaction (hal::As5600).
// The default value is a read that did not happen (reads resting after a stuck bus).
struct AngleSample {
  I2cStatus status = I2cStatus::kSkipped;
  bool magnet_ok = false;  // MD = 1, ML = 0, MH = 0; meaningful only when status == kOk
  uint16_t raw = 0;        // RAW ANGLE 0..4095; meaningful only when status == kOk
  uint32_t read_us = 0;    // how long the transaction took (the rest starts after it)

  static AngleSample Skipped() { return AngleSample{}; }
};

// Step 1: what the tick read. The E-stop, i-BUS, command and link fields come with the stages
// that read them (06 §5.2).
struct TickInputs {
  uint64_t now_us = 0;               // 64-bit time since boot (TickClock::Now), taken just
                                     // before the AS5600 read: the sample time of `angle`
  uint32_t dt_us = config::kTickUs;  // real time since the previous tick, clamped to 4-50 ms
  AngleSample angle;                 // Skipped() while DbwLogic::AngleReadAllowed() is false
  int32_t wheel_ticks = 0;           // drive encoder x4 count as read, without the sign
};

// One pulse line: pin 2 (steering) or pin 3 (drive).
// neutral = true: PwmOut writes its neutral duty constant and does not look at `us`. The driver
// learns the neutral pulse, so it must be the same duty count every time, never computed from
// an effort of zero (04 §8.1).
struct Pulse {
  bool neutral = true;
  float us = config::kPulseNeutralUs;  // used only when !neutral; OutputArbiter keeps it in
                                       // kPulseMinUs..kPulseMaxUs (04 §8.1)
};

// Step 5 result, written in step 6: pin 21 first, then pins 2 and 3 (04 §3).
// The default-constructed value IS the safe output of 04 §2: both pulses neutral, gate LOW.
// A stage without decision blocks (06 §8 stages 1-2) runs on exactly this value.
struct ActuatorOut {
  Pulse steer;
  Pulse drive;
  GateState gate = GateState::kLow;

  // Pin 21: HIGH in kHigh and kDrop (still DBW while centering before the drop, 04 §8.2).
  bool gate_pin_high() const { return gate != GateState::kLow; }
};

// The DbwStatus fields of one tick (04 §9.4), filled by StatusBuilder. uros::DbwNode adds the
// session offset to stamp_us and publishes it (06 §5.1).
struct StatusReport {
  uint64_t stamp_us = 0;           // boot time of this tick's AS5600 sample (TickInputs::now_us)
  float steering_angle = 0.0f;     // rad, + = left (AngleCheck)
  float steering_setpoint = 0.0f;  // rad; equals steering_angle while the loop is off
  float wheel_speed = 0.0f;        // m/s, + = forward (WheelSpeed)
  int32_t drive_ticks = 0;         // cumulative x4 count since boot, kDriveTicksSign applied
  DbwMode mode = DbwMode::kEstop;
  uint16_t faults = 0;  // FaultBits
};

// Steps 2-5 result.
struct TickOutputs {
  ActuatorOut actuator;  // stage 2: always the default, the safe output
  StatusReport status;
};

// Boot step 5 (04 §2): what DbwLogic::Begin() starts from. The E-stop pin joins in stage 3.
struct BootInputs {
  std::optional<uint16_t> c0;  // stored zero; nullopt = no valid record = "not calibrated"
};

}  // namespace mitt::core
