// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// mitt_config.h -- every fixed number of the DBW firmware, in ONE place (06 §3).
//
//   04 = docs/01_development/01_firmware/04_integrated_firmware_design.md (behaviour, numbers)
//   06 = docs/01_development/01_firmware/06_firmware_code_structure.md   (code layout, stages)
//
// The sections follow the section order of 04, so every value has exactly one home:
//   pins -> §3 loop -> §3.2 I2C/USB bounds -> §4.1 AngleCheck -> §4.2 RcInput -> §4.3 EstopSense
//   -> §4.4 CommandFreshness -> §5 Supervisor -> §6 steering -> §7 drive -> §8 pulses and gate
//   -> §9.1 session -> §9.2 names and zero service -> §9.3 gains -> §10 IMU
//
// Tags: every value carries one, with the 04 section it comes from.
//   [FROZEN]   official contract: docs/build/04-firmware.md pin table, mitt_msgs, dbw.md §12.
//              Do not change it here.
//   [SPEC]     set by an official design document (docs/design/, docs/build/) or a part's
//              documentation.
//   [MEASURE]  to be measured on the vehicle or the bench; until then a placeholder.
//   [POLICY]   not set by the official documents; chosen by the team (04), confirmed by test.
//   [TUNE]     tuned on the bench; the chosen value is committed here as the new default.
//
// Values that 04 leaves open (gain defaults and write limits, the effort ceilings, the drive
// watch counts N, M, K, K_run, u_noresp, a_max, u_static, ...) are added by the stage that
// uses them (06 §8), once they are chosen. They are never invented here.
//
// Vehicle constants (k, c_L, c_R, meters_per_tick, kDriveTicksSign) do not belong here: they are
// in config/vehicle_config.h (06 §3), which only src/app/ and src/uros_echo.cpp include.
//
// Plain C++ without Arduino: core includes this file and is built on the PC (06 §7).

#pragma once

#include <stdint.h>

namespace mitt::config {

// ---- Pins [FROZEN]: docs/build/04-firmware.md "The pin assignment" -------------------------
constexpr uint8_t kPinEncA = 0;         // drive encoder A (Hall latch), QDC
constexpr uint8_t kPinEncB = 1;         // drive encoder B (Hall latch), QDC
constexpr uint8_t kPinPwmSteer = 2;     // steering pulse -> signal MUX M1 -> MDDS30 RC1
constexpr uint8_t kPinPwmDrive = 3;     // drive pulse -> signal MUX M2 -> MDDS30 RC2
constexpr uint8_t kPinIbusRx = 15;      // Serial3 RX, i-BUS
constexpr uint8_t kPinImuScl = 16;      // Wire1 SCL1, BNO085 (fixed by hardware)
constexpr uint8_t kPinImuSda = 17;      // Wire1 SDA1, BNO085 (fixed by hardware)
constexpr uint8_t kPinAngleSda = 18;    // Wire SDA, AS5600 (fixed by hardware)
constexpr uint8_t kPinAngleScl = 19;    // Wire SCL, AS5600 (fixed by hardware)
constexpr uint8_t kPinEstopSense = 20;  // E-stop sense input, LOW = pressed (or wire off)
constexpr uint8_t kPinRelayGate = 21;   // relay MUX gate output, HIGH = DBW, LOW = STOCK

// Not in the pin table.
constexpr uint8_t kPinStatusLed = 13;   // [POLICY] §3.1: on-board LED, toggled once per tick
constexpr uint8_t kEncoderChannel = 1;  // [POLICY] QDC channel: QuadEncoder(1, 0, 1, 0), as in
                                        //          bench quad_count
constexpr uint8_t kPinSteerPot = 18;    // [POLICY] team 2026-12-19: the steering pot wiper on A4,
                                        //          the AS5600's SDA pin (SteerSensor::kPot, §4.1)

// ---- 04 §2 boot, §3 loop ---------------------------------------------------------------------
// One tick every 4.8 ms (~208 Hz): the average stays >= 200 Hz (safety.md §6 Stage 1) even when
// a tick is late now and then. A tick late by a whole period runs once, and the schedule
// restarts from then (core::TickClock).
constexpr uint32_t kTickUs = 4800;                // [POLICY] §3.1
constexpr uint32_t kDtMinUs = 4000;               // [POLICY] §3: the real dt is clamped to ...
constexpr uint32_t kDtMaxUs = 50000;              // [POLICY] §3: ... 4-50 ms
constexpr uint32_t kTickGapMaxDrivingUs = 20000;  // [POLICY] §3.1: longest tick interval in
                                                  //   ARMING, MANUAL_RC, AUTONOMOUS, CENTERING
                                                  //   (one 50 Hz pulse frame)
constexpr uint32_t kWatchdogMs = 250;             // [POLICY] §2: WDT3 timeout ("Record the
                                                  //   watchdog period you chose",
                                                  //   04-firmware.md §4.4)
// WDT_T4 turns window = 0 into a one-count window (~31 us at 32 kHz, see hal/watchdog.cpp): a
// refresh sooner than that after the previous one resets the chip. Watchdog::Feed() skips a
// refresh that would come sooner than this; the next tick feeds instead.
constexpr uint32_t kWatchdogMinFeedGapUs = 100;  // [POLICY] §3 step 7
constexpr uint32_t kDiagPeriodUs = 100000;       // [POLICY] §3, §9.3: diagnostic parameters
                                                 //   every 100 ms (P0)
constexpr uint32_t kImuStepMarginUs = 300;       // [POLICY] §3.1: an IMU step starts only if its
                                                 //   normal worst time + 0.3 ms fits before the
                                                 //   next tick

static_assert(kDtMinUs <= kTickUs && kTickUs <= kDtMaxUs, "dt clamp must contain the tick");
static_assert(kTickUs < kTickGapMaxDrivingUs, "the tick must fit the driving tick-gap bound");
static_assert(kWatchdogMinFeedGapUs < kDtMinUs, "the feed guard must never skip a normal tick");

// ---- 04 §3.2 bounds of blocking calls: I2C and USB -------------------------------------------
constexpr uint32_t kAngleI2cHz = 100000;  // [SPEC] §3.1: ~1 m of cable, "Run it at 100 kHz, not
                                          //   400" (03-electrical.md §3.5.2, boards.md J3)
constexpr uint32_t kI2cStuckUs = 10000;   // [POLICY] §3.2, §4.1: with the stock Wire, a read that
                                          //   takes longer than 10 ms means a stuck bus
constexpr uint32_t kXrceMtuBytes = 512;   // [SPEC] §9.1: XRCE custom transport MTU, the default
                                          //   of the micro_ros_arduino v2.0.8-humble build;
                                          //   src/uros/transport.cpp checks the built library
constexpr uint32_t kUsbFrameMaxBytes = 2 * kXrceMtuBytes + 8;  // [POLICY] §9.1: one XRCE frame
                                                               //   with every byte escaped, plus
                                                               //   framing
// Session creation (§3.2): one attempt, waiting at most 20 ms for the agent (library default
// 10 x 1000 ms). These are micro-ROS build options in microros/colcon.meta (06 §8 stage 2),
// compiled into lib/micro_ros_arduino; src/uros/session.cpp stops the build when they differ.
constexpr int kSessionCreateAttempts = 1;     // [POLICY] §3.2
constexpr int kSessionCreateIntervalMs = 20;  // [POLICY] §3.2

// ---- 04 §4.1 AngleCheck ----------------------------------------------------------------------
constexpr float kAngleMaxRateDegPerS = 600.0f;  // [POLICY] change between samples <= 600 deg/s x
                                                //   the real dt
constexpr uint32_t kAngleRecoverMs = 200;       // [POLICY] good samples this long -> angle_ok
constexpr float kAngleRangeMarginDeg = 3.0f;    // [POLICY] plausible: theta_R - 3 deg .. theta_L
                                                //   + 3 deg
constexpr uint32_t kAngleBusRestMs = 100;       // [POLICY] no AS5600 reads for 100 ms after a
                                                //   stuck bus (short failures do not rest)
constexpr float kAngleReferenceDeg = 1.0f;      // [POLICY] back from a magnet, range or rate fault
                                                //   more than 1 deg from the reference: latch
constexpr uint8_t kAs5600Address = 0x36;        // [SPEC] AS5600 7-bit I2C address (datasheet;
                                                //   Stage 0 hal.cpp, bench as5600_check)
constexpr uint16_t kAs5600Counts = 4096;        // [SPEC] 12-bit RAW ANGLE: one turn = 4096
                                                //   counts, differences wrap into -2048..2047

// ---- 04 §4.1 the steering angle sensor (team [POLICY] 2026-12-19) -----------------------------
// Which sensor reads the steering angle is picked per vehicle by config::kSteerSensor
// (config/vehicle_config.h). Both fill the same core::AngleSample with a 12-bit raw value, so
// AngleCheck, SteerGeometry, ZeroGate and the c0 record work the same with either.
//   kAs5600  the magnetic encoder on Wire, pins 18 and 19 (hal::As5600), docs/design/dbw.md §6.
//   kPot     a single-turn potentiometer on pin 18 = A4, read by the ADC (hal::SteerPot): the
//            fallback of dbw.md §6 and calibration.md §1, wired as in bench pot_check. Wire is
//            then never started: Wire.begin() takes pin 18 as SDA and pulls it against the wiper.
enum class SteerSensor : uint8_t { kAs5600, kPot };

// The pot sample of one tick (core::PotSampleFromReads). The zero service needs 0.5 s within
// 0.2 deg (kZeroStableDeg), about 2 counts with vehicle 2's pot k (0.0685 deg/count), and the
// bench showed 2-4 counts peak to peak with a median of 9 (pot_check, 2026-12-19). So the sample
// is the mean of the middle reads of 32: the 8 lowest and the 8 highest are dropped (spikes), the
// other 16 averaged (noise).
constexpr uint8_t kPotAdcBits = 12;            // [POLICY] 0..4095, the AS5600's raw range too
constexpr uint16_t kPotAdcMax = 4095;          // [POLICY] (1 << kPotAdcBits) - 1
constexpr uint8_t kPotReadsPerSample = 32;     // [TUNE] ADC reads per tick, no hardware averaging
constexpr uint8_t kPotTrimEach = 8;            // [TUNE] dropped at each end before averaging
constexpr uint16_t kPotRailMarginCounts = 40;  // [POLICY] within 40 counts (~32 mV) of 0 or 4095:
                                               //   a wire off or a short (bench pot_check RAIL)
constexpr uint16_t kPotSpreadMaxCounts = 40;   // [TUNE] the averaged reads further apart than this
                                               //   (~2.7 deg on vehicle 2): no steady wiper voltage

static_assert(kPotAdcMax == (1u << kPotAdcBits) - 1, "kPotAdcMax must match kPotAdcBits");
static_assert(kPotAdcMax < kAs5600Counts, "the pot raw value must fit the 12-bit c0 record");
static_assert(2 * kPotTrimEach < kPotReadsPerSample, "the pot trim must leave reads to average");

// ---- 04 §4.2 RcInput (FS-iA6B i-BUS on Serial3) ----------------------------------------------
constexpr uint32_t kIbusBaud = 115200;         // [SPEC] 8N1, not inverted (04-firmware.md §4.5)
constexpr uint32_t kIbusRxExtraBytes = 512;    // [POLICY] Serial3.addMemoryForRead() >= 512 B
                                               //   (~16 frames, 120 ms)
constexpr uint32_t kRcLossMs = 100;            // [POLICY] no new frame for 100 ms: rc_ok false,
                                               //   FAULT_RC_LOSS (steering design §4.2, D3)
constexpr uint16_t kRcChannelMinUs = 900;      // [POLICY] a used channel outside 900-2100 us is a
constexpr uint16_t kRcChannelMaxUs = 2100;     // [POLICY]   bad frame (decided 2026-12-16)
constexpr uint16_t kRcStickCenterUs = 1500;    // [POLICY] stick = (value - 1500) / 500 -> -1..+1
constexpr uint16_t kRcStickHalfRangeUs = 500;  // [POLICY]
constexpr float kRcStickDeadband = 0.05f;      // [POLICY] 5 % (steering design §4.2, D3)
constexpr float kRcOverride = 0.30f;           // [POLICY] CH1 or CH2 beyond 30 % = override
constexpr uint16_t kSwcKillBelowUs = 1250;     // [POLICY] SwC: < 1250 KILL, 1250-1750 MANUAL,
constexpr uint16_t kSwcAutoAboveUs = 1750;     // [POLICY]   > 1750 AUTO (decided 2026-12-16,
                                               //   the same as bench ibus_monitor)
constexpr uint8_t kSwcConfirmFrames = 2;       // [POLICY] same position in 2 frames in a row
constexpr uint16_t kLayerBOnAboveUs = 1764;    // [SPEC] SwA: Pololu 2806 SEL default, 1700 us
constexpr uint16_t kLayerBOffBelowUs = 1636;   // [SPEC]   +- 64 us hysteresis (same as the MUX)
// Channel numbers, 1-based as on the transmitter.
constexpr uint8_t kRcChSteer = 1;     // [POLICY] CH1 steering stick, right = target -
constexpr uint8_t kRcChThrottle = 2;  // [POLICY] CH2 throttle stick, up = forward
constexpr uint8_t kRcChLayerB = 5;    // [POLICY] CH5 SwA: Layer B
constexpr uint8_t kRcChMode = 6;      // [POLICY] CH6 SwC: KILL / MANUAL / AUTO (D1, 2026-12-16)

// ---- 04 §4.3 EstopSense ----------------------------------------------------------------------
constexpr uint32_t kEstopHighDebounceMs = 20;  // [POLICY] HIGH must last 20 ms; LOW is taken at
                                               //   once (never debounced)
constexpr uint32_t kEstopHoldoffMs = 1000;     // [MEASURE] hold-off after release; starts at 1 s,
                                               //   shortened only after MS3 times the MDDS30
// No driver-zero latch (Z1) and so no long E-stop cycle: team decision 2026-12-19 (04 §11 Z1
// "taken out"). The crew checks the power-up instead (core::EstopSense header).

// ---- 04 §4.4 CommandFreshness ----------------------------------------------------------------
constexpr uint32_t kCommandStaleMs = 500;  // [SPEC] dbw.md §10.3, safety.md §2 row 1

// ---- 04 §5 Supervisor ------------------------------------------------------------------------
constexpr uint32_t kArmingMs = 100;          // [POLICY] ARMING -> MANUAL_RC (relay contacts
constexpr uint32_t kArmingMaxMs = 150;       // [POLICY]   settle); never above 150 ms (§5.5)
constexpr float kCenteringTolDeg = 1.0f;     // [POLICY] CENTERING ends: within 1 deg ...
constexpr uint32_t kCenteringHoldMs = 150;   // [POLICY]   ... for 150 ms (steering design §3),
constexpr uint32_t kCenteringMaxMs = 1500;   // [POLICY]   or after 1.5 s,
constexpr float kCenteringStuckDeg = 0.5f;   // [POLICY]   or effort but not more than 0.5 deg
constexpr uint32_t kCenteringStuckMs = 500;  // [POLICY]   of motion in 0.5 s
// arm condition A1 "vehicle stopped" uses the §7 definition (kDriveWindowMs, kDriveStillTicks).

static_assert(kArmingMs <= kArmingMaxMs, "04 §5.5: ARMING must not exceed 150 ms");

// ---- 04 §6 steering (SteerControl) -----------------------------------------------------------
constexpr float kSteerContractRad = 0.3927f;      // [FROZEN] DbwCommand.msg: "Clamped by firmware
                                                  //   to +/- 0.3927 rad"
constexpr float kSteerTargetInsetDeg = 1.5f;      // [POLICY] target limit = end - 1.5 deg
constexpr float kSteerLimInsetDeg = 1.0f;         // [POLICY] LIM line = end - 1 deg
constexpr float kSteerRunawayInsetDeg = 0.5f;     // [POLICY] runaway line = end - 0.5 deg ...
constexpr uint32_t kSteerRunawayHoldMs = 300;     // [POLICY]   ... outside it for 300 ms: latch
constexpr float kAtLimitOnDeg = 1.0f;             // [POLICY] L1 (a): target clipped and theta
                                                  //   within 1 deg of that target limit
constexpr float kAtLimitOffDeg = 1.5f;            // [POLICY] (a) off: theta 1.5 deg inside it
constexpr float kAtLimitLimOffDeg = 0.5f;         // [POLICY] (b) off: theta 0.5 deg inside LIM
constexpr float kSteerRateRadPerS = 1.0f;         // [POLICY] R1: target rate limit, all modes
constexpr float kSteerDeadbandDeg = 0.5f;         // [TUNE] |e| <= 0.5 deg: u = 0
constexpr float kSteerIntegralMax = 0.2f;         // [POLICY] |I term| <= 0.2
constexpr float kSteerDFilterHz = 20.0f;          // [TUNE] low-pass on the measured angle rate
                                                  //   (steering design §4.3)
constexpr float kSteerStallEffortFrac = 0.5f;     // [POLICY] stall: |u| >= 0.5 x effort_max ...
constexpr float kSteerStallMoveDeg = 0.5f;        // [POLICY]   ... and less than 0.5 deg ...
constexpr uint32_t kSteerStallMs = 500;           // [POLICY]   ... in 0.5 s ...
constexpr float kSteerStallErrorDeg = 2.0f;       // [POLICY]   ... with |e| > 2 deg
constexpr float kSteerStallInwardEffort = 0.15f;  // [TUNE] u_stall_in: inward |u| during stall
constexpr float kSteerStallCenterDeg = 0.5f;      // [POLICY] |theta| < 0.5 deg: both sides 0
constexpr float kSteerStallReleaseDeg = 0.5f;     // [POLICY] release: 0.5 deg inward under
                                                  //   inward effort, or |e| <= 2 deg
constexpr float kRunawayStartDeg = 0.5f;          // [POLICY] check 1 starts when the target moved
                                                  //   more than 0.5 deg after arm
constexpr float kRunawayPassDeg = 0.5f;           // [POLICY] first motion 0.5 deg with u: pass
constexpr float kRunawayLatchDeg = 1.0f;          // [POLICY] first motion 1 deg against u: latch
// |steer effort| ceiling, applied again by OutputArbiter as the last gate (§8.1). Stage 3 has no
// steering loop and passes effort 0 (06 §8), so no steering effort may reach pin 2: 0. Stage 4
// replaces it with the [MEASURE] value of MS16.
constexpr float kSteerEffortCeiling = 0.0f;  // [POLICY] 06 §8 stage 3 (no controller yet)
// The deadband hysteresis and the gain defaults and limits: stage 4 (06 §8).

static_assert(kSteerEffortCeiling >= 0.0f && kSteerEffortCeiling <= 1.0f,
              "an effort ceiling is a fraction of the full pulse swing");

// ---- 04 §7 drive (DriveControl, WheelSpeed) --------------------------------------------------
constexpr float kDriveVmaxRc = 1.0f;             // [POLICY] m/s at full CH2, <= walking speed
constexpr float kDriveVmaxFwd = 1.0f;            // [POLICY] m/s forward cap
constexpr float kDriveVmaxRev = 0.5f;            // [POLICY] m/s reverse cap
constexpr uint32_t kDriveWindowMs = 200;         // [POLICY] speed and decisions use the net
                                                 //   motion in a 200 ms window
constexpr int32_t kDriveStillTicks = 1;          // [POLICY] "stopped" = net motion <= 1 tick in
                                                 //   the window (also arm condition A1, §5.1)
constexpr int32_t kDriveFirstMoveTicks = 2;      // [POLICY] first-move cap until 2 ticks with u
constexpr uint32_t kDriveNoRespMs = 1000;        // [POLICY] watch 1: no motion under effort, 1 s
constexpr uint32_t kDriveStartPolarityMs = 200;  // [POLICY] watch 2: start polarity is checked
                                                 //   after CRP lasted 200 ms
constexpr uint32_t kDriveRunDropMs = 300;        // [POLICY] watch 4: effort held for 0.3 s: latch
// |drive effort| ceiling, applied again by OutputArbiter (§8.1). Stage 3 has no drive loop and
// passes effort 0 (06 §8), so no drive effort may reach pin 3: 0. Stage 5 replaces it with the
// [MEASURE] value.
constexpr float kDriveEffortCeiling = 0.0f;  // [POLICY] 06 §8 stage 3 (no controller yet)
// u_noresp, N, M, K, K_run, a_max, u_static and the gains: stage 5 (06 §8).

static_assert(kDriveEffortCeiling >= 0.0f && kDriveEffortCeiling <= 1.0f,
              "an effort ceiling is a fraction of the full pulse swing");

// ---- 04 §8 pulses (OutputArbiter, PwmOut) and relay gate -------------------------------------
constexpr float kPulseNeutralUs = 1500.0f;   // [SPEC] "emit exactly 1.5 ms on both lines"
                                             //   (04-firmware.md §4.3 rule 2). PwmOut writes it as
                                             //   a duty constant, never computed (§8.1)
constexpr float kPulseMinUs = 1000.0f;       // [POLICY] §8.1: pulses are clamped to 1000-2000 us
constexpr float kPulseMaxUs = 2000.0f;       // [POLICY]
constexpr float kPulseUsPerEffort = 500.0f;  // [POLICY] §8.1: pulse = 1500 + effort x 500 us
constexpr uint32_t kPwmFrameHz = 50;         // [MEASURE] dbw.md §12 "measure at Stage 1, then pin"
                                             //   (MS2). Pins 2 and 3 share one FlexPWM timer
constexpr uint8_t kPwmResolutionBits = 15;   // [POLICY] at 50 Hz one count = 0.61 us
// Pad drive of pins 2 and 3 (IOMUXC SW_PAD_CTL: DSE drive strength, SPEED; SRE stays 0 = slow
// slew). analogWrite() leaves the pad at its reset value (cores/teensy4/pwm.c "TODO: pad config
// register"): DSE 6, SPEED 2. [MEASURE] vehicle 2, 2026-12-20: with that pad, the pulse edges
// broke Wire1 reads of the BNO085 mid-packet (Teensy I2C kShort, then the BNO085 NAKs for 4-7 s),
// /imu/data came in short bursts ~14 s apart; with the PWM off, or with DSE 1 / SPEED 0, no read
// failed in 40 s (~120 samples/s). DSE 1 = R0 (150 ohm at 3.3 V): an edge of tens of ns into the
// signal MUX, nothing for a 1000-2000 us servo pulse.
constexpr uint8_t kPwmPadDse = 1;    // [MEASURE] weakest drive (i.MX RT1060 RM, SW_PAD_CTL DSE)
constexpr uint8_t kPwmPadSpeed = 0;  // [MEASURE] 50 MHz, the slowest setting
constexpr uint32_t kGateDropPwmPeriods = 2;  // [POLICY] §8.2 G2: neutral for two PWM periods
                                             //   after centering, then the gate goes LOW
constexpr uint32_t kGateDropAfterNeutralUs =
    kGateDropPwmPeriods * (1000000u / kPwmFrameHz);  // 40 ms at 50 Hz

static_assert(kPulseMinUs < kPulseNeutralUs && kPulseNeutralUs < kPulseMaxUs,
              "neutral must lie inside the pulse range");
static_assert(1000000.0f / kPwmFrameHz > kPulseMaxUs,
              "the longest pulse must fit in one PWM frame (MS2 frame rate)");

// ---- 04 §9.1 micro-ROS session ---------------------------------------------------------------
constexpr uint32_t kPingPeriodWaitingMs = 500;     // [POLICY] WAITING_AGENT: ping every 500 ms,
constexpr int kPingTimeoutWaitingMs = 3;           // [POLICY]   timeout 3 ms (§3.2; the library
                                                   //   may wait ~2 x 3 + 1 ms, uros/session.h)
constexpr uint32_t kPingPeriodConnectedMs = 1000;  // [POLICY] CONNECTED: ping every 1 s,
constexpr int kPingTimeoutConnectedMs = 10;        // [POLICY]   at most 10 ms (MS10);
constexpr uint8_t kPingFailLimit = 3;              // [POLICY]   3 failures in a row: drop
constexpr int kEntityTimeoutMs = 20;               // [POLICY] one entity per loop pass, <= 20 ms
                                                   //   per XRCE request (a publisher is 3)
constexpr int kFirstSyncTimeoutMs = 20;            // [POLICY] first time sync (last CREATING
constexpr uint8_t kFirstSyncTries = 3;             // [POLICY]   step): 20 ms, up to 3 tries
constexpr uint32_t kSyncPeriodMs = 10000;          // [POLICY] periodic sync every 10 s,
constexpr int kSyncTimeoutMs = 10;                 // [POLICY]   at most 10 ms,
constexpr uint32_t kSyncRetryMs = 1000;            // [POLICY]   1 s later after a failure,
constexpr uint8_t kSyncFailLimit = 2;              // [POLICY]   2 failures in a row: drop
constexpr int kServiceReplyTimeoutMs = 10;         // [POLICY] all six services (parameter server
                                                   //   5, zero 1), not the 1000 ms default
constexpr uint32_t kStampOffsetStepUs = 1000;      // [POLICY] a shrinking session offset is
                                                   //   followed by <= 1 ms per tick

// ---- 04 §9.2 names, domain, zero service -----------------------------------------------------
constexpr const char* kNodeName = "mitt_dbw";                    // [POLICY] Stage 0 name
constexpr const char* kTopicCommand = "/mitt/dbw/command";       // [SPEC] dbw.md §10.1
constexpr const char* kTopicStatus = "/mitt/dbw/status";         // [SPEC] dbw.md §10.1
constexpr const char* kTopicImu = "/imu/data";                   // [SPEC] 04-firmware.md IMU table
constexpr const char* kImuFrameId = "imu_link";                  // [SPEC] 04-firmware.md IMU table
constexpr const char* kServiceZero = "/mitt/dbw/zero_steering";  // [POLICY] Stage 0 name;
                                                                 //   calibration.md §1.1 gives
                                                                 //   none
constexpr uint32_t kDomainIdBase = 10;    // [SPEC] software.md §3.4: "Vehicle N uses ROS domain
                                          //   10 + N"
constexpr uint32_t kZeroStableMs = 500;   // [POLICY] zero accepted only if the raw value was
constexpr float kZeroStableDeg = 0.2f;    // [POLICY]   stable 0.5 s within the counts of 0.2 deg
constexpr float kZeroEndCheckDeg = 0.5f;  // [POLICY] end check: both ends within 0.5 deg of
                                          //   c_L and c_R (§4.1, §9.2)
// The node's services: the zero service (stage 3) and the parameter server's five (stage 4).
// A micro-ROS build option (microros/colcon.meta RMW_UXRCE_MAX_SERVICES); src/uros/dbw_node.cpp
// stops the build when lib/micro_ros_arduino has room for fewer.
constexpr int kServicesMax = 6;  // [POLICY] parameter server 5 + zero 1 (§9.2)
// The c0 record in EEPROM keeps the Stage 0 format, so the c0 saved by Stage 0 firmware is read as
// is (06 §8): { uint32 magic, uint16 c0, uint16 ~c0 } at this address (core/calibration/c0_record).
constexpr int kC0RecordAddress = 0;               // [POLICY] Stage 0 src/calibration.cpp kAddr
constexpr uint32_t kC0RecordMagic = 0x4D445A30u;  // [POLICY] "MDZ0", Stage 0 kMagic

// ---- 04 §9.3 gain defaults [TUNE] and write limits [POLICY] ---------------------------------
// Added with the steering (stage 4) and drive (stage 5) controllers (06 §8).

// ---- 04 §10 IMU (ImuReader) ------------------------------------------------------------------
constexpr uint8_t kImuChunkBytes = 32;           // [POLICY] one read <= 32 B incl. the 4 B
                                                 //   header (bench imu_check kChunk)
constexpr uint32_t kImuReportIntervalUs = 9000;  // [POLICY] requested report interval, a bit
                                                 //   under 10 ms
constexpr uint32_t kImuMaxAgeMs = 20;            // [POLICY] publish only with gyro and accel
                                                 //   younger than 20 ms
constexpr uint32_t kImuNoReportFaultMs = 200;    // [POLICY] no new orientation report: FAULT
constexpr uint32_t kImuRetryMs = 1000;           // [POLICY] FAULT -> INIT after 1 s
// The Wire1 speed (T1), the orientation report (T2), the covariances [TUNE] and the I2C address
// (part documentation): with the IMU stage (06 §8).

}  // namespace mitt::config
