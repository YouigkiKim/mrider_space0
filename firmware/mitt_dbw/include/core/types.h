// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Shared enums of the decision code (06 §4.3). Decision code: no Arduino, no micro-ROS.
//
// Each type comes with the stage that first uses it (06 §8). Stage 1 needs only GateState;
// the rest of the 06 §4.3 table (SupervisorState, DbwMode, EstopPhase, SwcPos, LayerB,
// I2cStatus, FaultBits, VehicleParams) is added in stages 2-3.

#pragma once

#include <stdint.h>

namespace mitt::core {

// Relay MUX gate (04 §8.2). kDrop = still DBW, centering before the gate goes LOW. Pin 21 is
// HIGH in kHigh and kDrop (ActuatorOut::gate_pin_high()). The gate value travels as this one
// enum only.
enum class GateState : uint8_t { kLow, kHigh, kDrop };

}  // namespace mitt::core
