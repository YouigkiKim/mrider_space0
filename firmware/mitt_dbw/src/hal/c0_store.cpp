// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0

#include "hal/c0_store.h"

#include <EEPROM.h>  // only in this file
#include <stdint.h>

#include <optional>

#include "config/mitt_config.h"
#include "core/calibration/c0_record.h"

namespace mitt::hal {

std::optional<uint16_t> C0Store::Load() const {
  core::C0Record record{};
  EEPROM.get(config::kC0RecordAddress, record);  // a read: no flash write, interrupts stay on
  return core::ParseC0Record(record);
}

}  // namespace mitt::hal
