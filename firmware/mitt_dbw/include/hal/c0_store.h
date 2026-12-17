// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// C0Store: the steering zero c0 in EEPROM (04 §2 step 5). It moves the bytes; the record format
// and its check are core/calibration/c0_record, PC-tested. The format is the Stage 0 one (06 §8),
// so the c0 that Stage 0 firmware saved is read as is.
//
// Stage 2 only loads. Save() (write, then read back) comes with the zero service in stage 3
// (06 §5.5, §8): an EEPROM write turns all interrupts off and may erase a sector for hundreds of
// ms (04 §3.2, §9.2), so it may only run in the states the zero service allows.
// <EEPROM.h> is included by src/hal/c0_store.cpp only.
//
// Exception to "constructors store values only" (06 §1 rule 7), like QuadEncoder's
// (hal/drive_encoder.h): <EEPROM.h> defines a static EEPROMClass object in every file that
// includes it, and its constructor calls eeprom_initialize(), which scans the 63 flash sectors of
// the EEPROM emulation (framework-arduinoteensy 1.162.0 = teensy@6.0.0, libraries/EEPROM/EEPROM.h
// lines 126 and 206, cores/teensy4/eeprom.c). That runs during static initialisation, before
// setup() and so before the watchdog and the neutral pulses. It only reads flash, so it is
// harmless; a second file that includes <EEPROM.h> would scan again.

#pragma once

#include <stdint.h>

#include <optional>

namespace mitt::hal {

class C0Store {
 public:
  // The stored c0, or nullopt when the record is missing or corrupt: "not calibrated"
  // (angle_ok false), where Stage 0 fell back to 2048 (04 §4.1).
  std::optional<uint16_t> Load() const;
};

}  // namespace mitt::hal
