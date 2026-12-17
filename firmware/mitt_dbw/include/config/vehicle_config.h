// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// vehicle_config.h -- the constants that differ per vehicle, selected by MITT_VEHICLE (04 §2,
// 06 §3). Everything else is in config/mitt_config.h.
//   k                kSteerDegPerCount   deg per AS5600 count, signed (04 §4.1)
//   c_L, c_R         kSteerRawLeft/Right AS5600 raw value at full left / right lock (04 §4.1)
//   meters_per_tick  kMetersPerTick      drive encoder distance per x4 count (04 §7)
//   kDriveTicksSign  +1 or -1, so that drive_ticks grows when the car rolls forward (04 §7)
// The end angles are not stored: theta_L = k (c_L - c0) and theta_R = k (c_R - c0) are computed
// from c0 at boot and on every zero, so the limits follow a re-zero (04 §4.1).
//
// Included only by src/app/firmware.cpp, which hands the values to core::DbwLogic as
// core::VehicleParams and the domain ID to uros::Session, and by the entry point
// src/uros_echo.cpp (06 §3; test/host/run_host_tests.sh checks it). The PC tests use
// test/host/sim/vehicle_fixture.h instead, so they build without MITT_VEHICLE.
// A vehicle without measured values gets no branch: its build stops at the #error below.

#pragma once

#include <stdint.h>

#if !defined(MITT_VEHICLE)
#error "MITT_VEHICLE is not defined: build an env that sets it (platformio.ini, -D MITT_VEHICLE=N)"

#elif MITT_VEHICLE == 2

// Team decision 2026-12-17 (06 §3, §8): the code comes first, the values are measured later. The
// commit that fills in the measured values deletes this #warning.
// One string literal spliced across lines (backslash-newline): it prints as one line.
#warning \
    "vehicle 2 constants are PLACEHOLDERS (k, c_L, c_R, meters_per_tick, \
kDriveTicksSign). Measure them (06 §8 step 0) before the stage 2 angle checks. Do not run \
closed-loop steering (stage 4) on the car with them."

namespace mitt::config {

constexpr uint32_t kVehicle = 2;  // domain ID = kDomainIdBase + kVehicle = 12 (04 §9.1)

// k [MEASURE] 04 §4.1. TODO [MEASURE]: k = (theta_L - theta_R) / (c_L - c_R) from bench
// as5600_check and an angle gauge (06 §8 step 0, calibration.md §1.2). Placeholder: one 12-bit
// turn per 360 deg, the Stage 0 placeholder.
constexpr float kSteerDegPerCount = 360.0f / 4096.0f;

// c_L, c_R [MEASURE] 04 §4.1. TODO [MEASURE]: the raw values at full left and full right lock
// (bench as5600_check, 06 §8 step 0). Placeholders derived from the end angles measured
// 2026-11-28 on the front right wheel, theta_L = +15.52 deg and theta_R = -20.46 deg
// (docs/03_validation/04_simulation/01_sim_vs_real.md), with the placeholder k and c0 = 2048:
// c = 2048 + theta / k, rounded (2048 + 176.6 -> 2225, 2048 - 232.8 -> 1815). With a stored c0
// far from 2048 they do not describe the car.
constexpr uint16_t kSteerRawLeft = 2225;
constexpr uint16_t kSteerRawRight = 1815;

// meters_per_tick [MEASURE] 04 §7. TODO [MEASURE]: the rollout (calibration.md §2.1). Until then
// the temporary value of 04 §7: the loaded rolling circumference 0.643 m
// (ros2_ws/src/mitt_description/config/vehicles/vehicle2.yaml, 2026-10-30) over 36 counts per
// wheel revolution (18 magnets -> 9 electrical cycles x4 decoding, docs/build/06-bench-test.md
// Stage 4 table "36 counts/rev (computed)"): ~17.9 mm per tick. 04 §7 also asks to check that
// 0.643 m is the wheel that carries the encoder.
constexpr float kMetersPerTick = 0.643f / 36.0f;

// kDriveTicksSign [MEASURE] 04 §7. TODO [MEASURE]: roll the car forward by hand and check that
// drive_ticks grows; if not, set -1 (or swap the A and B wires) and record which was done.
constexpr int8_t kDriveTicksSign = +1;

}  // namespace mitt::config

#else
#error "this MITT_VEHICLE has no measured constants: add its branch here first (06 §3, §11)"
#endif
