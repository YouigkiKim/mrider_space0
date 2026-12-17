// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "hal/i2c_bus.h"

#include <Arduino.h>
#include <Wire.h>  // only in this file (06 §1 rule 9)
#include <stdint.h>

#include "config/mitt_config.h"
#include "core/types.h"

namespace mitt::hal {
namespace {

TwoWire& Port(I2cPort port) { return port == I2cPort::kWire1 ? Wire1 : Wire; }

// endTransmission() result of the stock Teensy 4 Wire (libraries/Wire/WireIMXRT.cpp,
// framework-arduinoteensy 1.162.0 = teensy@6.0.0): 0 ok, 2 NACK, 4 busy bus (after the 16 ms idle
// wait), lost arbitration or the 50 ms timeout, 5 FIFO error.
constexpr uint8_t kTxOk = 0;
constexpr uint8_t kTxNack = 2;

}  // namespace

void I2cBus::Begin() {
  TwoWire& wire = Port(port_);
  wire.begin();
  wire.setClock(clock_hz_);
}

core::I2cStatus I2cBus::ReadRegister(uint8_t address, uint8_t reg, uint8_t* buf, uint8_t n) {
  TwoWire& wire = Port(port_);
  const uint32_t start_us = micros();

  wire.beginTransmission(address);
  wire.write(reg);
  const uint8_t tx = wire.endTransmission(false);  // no stop: a repeated start into the read
  const bool slow_write = micros() - start_us > config::kI2cStuckUs;

  uint8_t got = 0;
  bool ok = false;
  if (tx == kTxOk && !slow_write) {  // a stuck write phase never pays for a read phase too
    got = wire.requestFrom(address, n);
    ok = got == n && wire.available() == n;  // both, see the header
    if (ok) {
      for (uint8_t i = 0; i < n; ++i) buf[i] = static_cast<uint8_t>(wire.read());
    }
  }
  while (wire.available() > 0) wire.read();  // no bytes left over for the next transaction

  last_took_us_ = micros() - start_us;
  if (last_took_us_ > config::kI2cStuckUs) return core::I2cStatus::kBusStuck;
  if (ok) return core::I2cStatus::kOk;
  if (tx == kTxNack || (tx == kTxOk && got == 0)) return core::I2cStatus::kNak;
  return core::I2cStatus::kShort;  // too few bytes, or another quick failure: no rest either
}

}  // namespace mitt::hal
