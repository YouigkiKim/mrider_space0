// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// I2cBus: one Teensy I2C port. <Wire.h> is included by src/hal/i2c_bus.cpp only (06 §1 rule 9),
// which is why the port is picked by enum and not passed as TwoWire& (06 §4.1). The one place
// that judges success and "bus stuck", for every I2C device (the AS5600 now, the IMU later):
//   - Success = requestFrom() returned the count asked for AND available() right after it is
//     that count too (04 §3.2, §4.1). The receive buffer is drained after every transaction, so a
//     failed one never leaves bytes for the next (the stock requestFrom() returns early on a
//     busy bus without clearing the buffer, WireIMXRT.cpp).
//   - Bound (04 §3.2): the stock Teensy Wire waits up to 16 ms for an idle bus (then
//     force_clock()) and up to 50 ms per transfer, ~15-66 ms on a stuck bus. A transaction that
//     took longer than config::kI2cStuckUs is kBusStuck (AngleCheck then rests the reads for
//     100 ms). A write phase that slow is reported at once, without the read phase, so one
//     ReadRegister() costs at most one stuck transfer plus 10 ms.
//   - Short failures (NACK, fewer bytes) are kNak / kShort: no rest (04 §4.1).
// The Wire copy with shorter timeouts (04 §10 T4) would replace src/hal/i2c_bus.cpp only.

#pragma once

#include <stdint.h>

#include "core/types.h"

namespace mitt::hal {

enum class I2cPort : uint8_t {
  kWire,   // SDA 18, SCL 19: AS5600 (config::kPinAngleSda, kPinAngleScl)
  kWire1,  // SDA1 17, SCL1 16: BNO085, with the IMU stage (config::kPinImuSda, kPinImuScl)
};

class I2cBus {
 public:
  // Stores the values only (06 §1 rule 7); Begin() touches the port.
  I2cBus(I2cPort port, uint32_t clock_hz) : port_(port), clock_hz_(clock_hz) {}

  void Begin();  // boot step 3 (04 §2): pins and clock

  // Writes the register address `reg`, then reads n bytes after a repeated start: one
  // transaction. buf is written only when the result is kOk.
  core::I2cStatus ReadRegister(uint8_t address, uint8_t reg, uint8_t* buf, uint8_t n);

  // How long the last ReadRegister() took [us]; the read rest starts after it (04 §4.1).
  uint32_t last_took_us() const { return last_took_us_; }

 private:
  const I2cPort port_;
  const uint32_t clock_hz_;
  uint32_t last_took_us_ = 0;
};

}  // namespace mitt::hal
