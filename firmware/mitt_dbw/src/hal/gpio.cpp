// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "hal/gpio.h"

#include <Arduino.h>

#include "config/mitt_config.h"

namespace mitt::hal {

void RelayGate::BeginLow() {
  // The output latch is set LOW before the pin becomes an output, so the pin never drives HIGH,
  // not even for an instant. Until then the relay board's pull-down holds the gate LOW (04 §2).
  digitalWriteFast(config::kPinRelayGate, LOW);
  pinMode(config::kPinRelayGate, OUTPUT);
  digitalWriteFast(config::kPinRelayGate, LOW);  // STOCK
}

void RelayGate::Write(bool high) { digitalWriteFast(config::kPinRelayGate, high ? HIGH : LOW); }

void StatusLed::Begin() { pinMode(config::kPinStatusLed, OUTPUT); }

void StatusLed::Toggle() { digitalToggleFast(config::kPinStatusLed); }

}  // namespace mitt::hal
