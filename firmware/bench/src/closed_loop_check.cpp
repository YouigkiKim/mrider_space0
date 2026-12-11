// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Bench: EVERY sensor in one image, plus a closed steering position loop you can arm by hand.
// Stage 1 of docs/build/04-firmware.md §4.4 on the bench -- the Merge 1 claim "the vehicle steers to
// a commanded angle under firmware control, wheels off the ground" -- BEFORE firmware/mitt_dbw has
// the loop (that needs micro-ROS commands, RC arm and the parameter server; 02_steering_design.md).
//
// It is a convenience, not a replacement: when a line here looks wrong, flash the single-purpose
// sketch (as5600_check, quad_count, imu_check, ibus_monitor, pwm_effort_check) and trust that one.
// The decision code (angle trust, PID, limit clamp, stall, step numbers) is steer_loop_core.h and is
// PC-tested in firmware/bench/test/ against a simulated motor.
//
// WHAT IS IN THIS IMAGE
//   AS5600 on Wire (18/19)     status, AGC, raw, angle = k*(raw - c0), trust check every 5 ms tick
//   drive encoder (QDC 0/1)    count
//   BNO085 on Wire1 (17/16)    presence only (scan). Angles: imu_check. Never polled in the loop.
//   i-BUS on Serial3 (pin 15)  CH1/CH2/CH5/CH6 and frame age. Monitor only -- the sticks do NOT steer
//                              here; CH5 > 1700 us (MUX on the receiver, Layer B) disarms the loop.
//   pin 2 (steer)              1500 us unless the loop is armed or `pulse` runs
//   pin 3 (drive), pin 21      exactly 1500 us / LOW (relay STOCK), always
//
// BENCH RULES (04-firmware.md §4.4, 02_steering_design.md §6.1)
//   wheels OFF the ground, steering motor on a CURRENT-LIMITED supply, relay MUX on DBW,
//   transmitter SwA LOW (MUX = Teensy). Power order: Teensy -> receiver/MUX -> MDDS30 LAST.
//   Hands clear of the wheels while armed. SPACE (or `x`) disarms at once: 1500 us.
//
// ORDER OF USE (type `help`)
//   1. sensors   watch the status line: magnet OK, AGC 40..90, encoder counts when the wheel turns
//   2. zero      wheels straight ahead            -> c0
//   3. left      turn the wheels to the LEFT lock  -> sign of k (left = +) and the left lock angle
//      right     turn the wheels to the RIGHT lock -> the right lock angle; soft limit = smaller - 1 deg
//   4. pulse 0.10    open loop 0.3 s: which way did the angle move?  -> esign +1 or -1
//   5. arm, then sp 5 / sp -5 / sp 0       closed loop
//   6. step 10   the Merge 1 numbers: 90 % rise <= 400 ms, overshoot <= 15 %, steady <= 1.0 deg
//   7. save      keep c0, locks, k sign, effort sign and gains in EEPROM (bench area, not mitt_dbw's)

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include <EEPROM.h>
#include <QuadEncoder.h>
#include <Watchdog_t4.h>
#include <Wire.h>

#include "steer_loop_core.h"

using steer::kDeg;

namespace {

// ---- pins (docs/build/04-firmware.md pin table; same as mitt_config.h) ----
constexpr uint8_t kPinEncA = 0, kPinEncB = 1;
constexpr uint8_t kPinSteer = 2, kPinDrive = 3;
constexpr uint8_t kPinRelay = 21;
constexpr uint8_t kPinSense = 20;   // E-stop sense (relay-coil supply divider): HIGH = released, LOW = pressed / wire open
constexpr uint8_t kPinLoop = 13;

// ---- timing ----
constexpr uint32_t kTickUs = 5000;     // 200 Hz, = mitt_dbw kControlHz
constexpr float kDt = kTickUs * 1e-6f;
constexpr uint32_t kWatchdogMs = 250;  // = mitt_config.h kWatchdogMs

// ---- pulses ----
constexpr uint8_t kResBits = 15;
constexpr float kFrameHz = 50.0f;      // [MEASURE] mitt_config.h kPwmFrameHz
constexpr float kNeutralUs = 1500.0f;
constexpr float kSpanUs = 500.0f;
constexpr float kPulseCap = 0.20f;     // `pulse` open loop: never more than this
constexpr uint32_t kPulseMs = 300;

// ---- AS5600 ----
constexpr uint8_t kAS5600 = 0x36;
constexpr uint8_t kStatusMD = 0x20, kStatusML = 0x10, kStatusMH = 0x08;
constexpr float kDegPerCountAbs = 360.0f / 4096.0f;  // magnet on the kingpin axis: 1:1

// ---- i-BUS ----
constexpr uint32_t kRcFreshMs = 100;   // = ibus_monitor kTimeoutMs
constexpr uint16_t kSelSlaveUs = 1700; // Pololu 2806 default threshold: above = receiver drives

// ---- EEPROM: bench area, far from mitt_dbw's c0 record at address 0 ----
constexpr int kEeAddr = 512;
constexpr uint32_t kEeMagic = 0x4D434C31;  // "MCL1"
struct Saved {
  uint32_t magic;
  int16_t c0, raw_left, raw_right;
  int8_t k_sign, effort_sign;
  float kp, ki, kd, effort_max;
  uint32_t check;
};

WDT_T4<WDT3> g_wdt;
QuadEncoder g_enc(1, kPinEncA, kPinEncB, 0);

// calibration
int32_t g_c0 = -1, g_raw_left = -1, g_raw_right = -1;
int g_k_sign = 0;       // 0 = unknown until `left`
int g_effort_sign = 0;  // 0 = unknown until `pulse` / `esign`

// sensors
int32_t g_raw = 0;
uint8_t g_status = 0, g_agc = 0;
bool g_read_ok = false, g_magnet_ok = false;
float g_ang = NAN;
steer::AngleTrust g_trust;

// i-BUS
uint8_t g_rx_mem[512];
uint8_t g_buf[32];
uint8_t g_idx = 0;
uint16_t g_ch[14] = {0};
uint32_t g_rc_frames = 0, g_rc_bad = 0, g_rc_last_ms = 0;
bool g_rc_ever = false;

// loop
steer::SteerLoop g_loop;
steer::LoopOut g_out;
bool g_armed = false;
float g_sp = 0.0f;  // rad
float g_effort_cmd = 0.0f;  // effort actually written (angle terms), for display

// open-loop pulse
bool g_pulsing = false;
float g_pulse_e = 0.0f;
uint32_t g_pulse_end_ms = 0;
float g_pulse_ang0 = NAN;

// sequences: step test and sweep
struct Seg { float sp_deg; float hold_s; };
Seg g_seq[8];
int g_seq_n = 0, g_seq_i = -1;
float g_seq_t = 0.0f;
steer::StepMeter g_meter;
bool g_sweep = false;
float g_sweep_amp = 0.0f, g_sweep_period = 4.0f, g_sweep_t = 0.0f;
int g_sweep_cycles = 3;
double g_sweep_sq = 0.0;
uint32_t g_sweep_n = 0;

// logging / display
bool g_rc_steer = false;  // `rc on`: while armed, CH1 stick = steering ANGLE (Layer A, design 4.2)
bool g_log = false;
bool g_slog = false;  // sensor stream, 100 Hz, armed or not (tools/sensor_test.py)
uint32_t g_log_dropped = 0;
uint32_t g_last_line_ms = 0;
uint32_t g_tick = 0;
// Relay MUX gate (pin 21) + E-stop sense (pin 20), same rules as estop_relay_check: the gate goes HIGH only on
// `relay on` with the sense HIGH, drops by itself the moment the sense goes LOW, and never comes back on its own.
bool g_gate = false;
bool g_sense = false;
uint32_t g_sense_changes = 0;
uint32_t g_next_tick_us = 0;
bool g_banner = false;
bool g_loop_pin = false;
char g_line[64];
uint8_t g_line_n = 0;
uint32_t g_overruns = 0;

// ------------------------------------------------------------------------------------------
float SoftLimitRad() {
  if (g_c0 < 0 || g_raw_left < 0 || g_raw_right < 0 || g_k_sign == 0) return 0.0f;
  const float kdeg = g_k_sign * kDegPerCountAbs;
  const float l = fabsf(steer::RawToRad(g_raw_left, g_c0, kdeg));
  const float r = fabsf(steer::RawToRad(g_raw_right, g_c0, kdeg));
  float lim = (l < r ? l : r) - 1.0f * kDeg;
  if (lim > 22.5f * kDeg) lim = 22.5f * kDeg;  // [FROZEN] dbw.md §12
  return lim > 0.0f ? lim : 0.0f;
}

uint32_t Duty(float us) { return (uint32_t)lroundf(us * kFrameHz * (float)(1u << kResBits) / 1e6f); }

// effort in ANGLE terms (+ = angle grows). The effort sign maps it onto the wire.
void WriteSteer(float effort_angle) {
  float e = steer::Clamp(effort_angle, -1.0f, 1.0f);
  g_effort_cmd = e;
  const float wire = (g_effort_sign == 0) ? 0.0f : e * (float)g_effort_sign;
  analogWrite(kPinSteer, Duty(wire == 0.0f ? kNeutralUs : kNeutralUs + wire * kSpanUs));
}

void WriteSteerRaw(float wire) {  // open loop, before the effort sign is known
  const float w = steer::Clamp(wire, -kPulseCap, kPulseCap);
  analogWrite(kPinSteer, Duty(w == 0.0f ? kNeutralUs : kNeutralUs + w * kSpanUs));
}

void Disarm(const char* why) {
  const bool was = g_armed || g_seq_i >= 0 || g_sweep || g_pulsing;
  g_armed = false;
  g_rc_steer = false;
  g_seq_i = -1;
  g_sweep = false;
  g_pulsing = false;
  g_effort_cmd = 0.0f;
  analogWrite(kPinSteer, Duty(kNeutralUs));
  if (was) Serial.printf("DISARMED (%s) -> steer 1500 us\n", why);
}

// ------------------------------------------------------------------------------------------
bool ReadReg(uint8_t reg, uint8_t* out) {
  Wire.beginTransmission(kAS5600);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAS5600, (uint8_t)1) != 1) return false;
  *out = (uint8_t)Wire.read();
  return true;
}

bool ReadRaw(int32_t* out) {
  Wire.beginTransmission(kAS5600);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAS5600, (uint8_t)2) != 2) return false;
  const uint8_t hi = (uint8_t)Wire.read();
  const uint8_t lo = (uint8_t)Wire.read();
  *out = ((int32_t)(hi & 0x0F) << 8) | lo;
  return true;
}

void ReadAngle(uint32_t now_us) {
  uint8_t st = 0;
  int32_t raw = 0;
  g_read_ok = ReadReg(0x0B, &st) && ReadRaw(&raw);
  if ((g_tick % 20) == 0) {
    uint8_t agc = 0;
    if (ReadReg(0x1A, &agc)) g_agc = agc;
  }
  if (g_read_ok) {
    g_status = st;
    g_raw = raw;
  }
  g_magnet_ok = g_read_ok && (st & kStatusMD) && !(st & kStatusML) && !(st & kStatusMH);
  const float kdeg = (g_k_sign == 0 ? 1 : g_k_sign) * kDegPerCountAbs;
  g_ang = (g_read_ok && g_c0 >= 0) ? steer::RawToRad(g_raw, g_c0, kdeg) : NAN;
  // Without c0 there is no angle to trust; the loop cannot arm before `zero` anyway.
  g_trust.Update(g_magnet_ok && g_c0 >= 0, g_c0 >= 0 ? g_ang : 0.0f, now_us);
}

// ------------------------------------------------------------------------------------------
bool FeedIbus(uint8_t b) {
  if (g_idx == 0) {
    if (b == 0x20) g_buf[g_idx++] = b;
    return false;
  }
  if (g_idx == 1) {
    if (b == 0x40) g_buf[g_idx++] = b;
    else g_idx = (b == 0x20) ? 1 : 0;
    return false;
  }
  g_buf[g_idx++] = b;
  if (g_idx < 32) return false;
  g_idx = 0;
  uint16_t sum = 0xFFFF;
  for (int i = 0; i < 30; ++i) sum = (uint16_t)(sum - g_buf[i]);
  if (sum != (uint16_t)(g_buf[30] | (g_buf[31] << 8))) {
    ++g_rc_bad;
    return false;
  }
  for (int c = 0; c < 14; ++c) g_ch[c] = (uint16_t)((g_buf[2 + 2 * c] | (g_buf[3 + 2 * c] << 8)) & 0x0FFF);
  return true;
}

void ReadIbus(uint32_t now_ms) {
  int budget = 96;  // bytes per tick: 3 frames, more than the ~130 frames/s the receiver sends
  while (budget-- > 0 && Serial3.available() > 0) {
    if (FeedIbus((uint8_t)Serial3.read())) {
      ++g_rc_frames;
      g_rc_last_ms = now_ms;
      g_rc_ever = true;
    }
  }
}

bool RcFresh(uint32_t now_ms) { return g_rc_ever && (uint32_t)(now_ms - g_rc_last_ms) <= kRcFreshMs; }

// ------------------------------------------------------------------------------------------
// A full scan is ~112 probes x ~0.1 ms; done 8 addresses per tick so the 5 ms tick and the watchdog
// keep their rhythm (feeding the WDT_T4 window watchdog more than once a tick resets the chip).
int g_scan_bus = 0;  // 0 idle, 1 Wire, 2 Wire1
uint8_t g_scan_addr = 0;
int g_scan_found = 0;

void Scan() {
  if (g_armed) {
    Serial.println(F("scan only while disarmed"));
    return;
  }
  Serial.println(F("--- I2C scan: Wire must be 0x36 alone, Wire1 0x4A or 0x4B alone ---"));
  g_scan_bus = 1;
  g_scan_addr = 0x08;
  g_scan_found = 0;
  Serial.print(F("Wire  (18/19) AS5600:"));
}

void ScanTick() {
  if (g_scan_bus == 0 || g_armed) return;
  TwoWire& bus = (g_scan_bus == 1) ? Wire : Wire1;
  for (int k = 0; k < 8 && g_scan_addr <= 0x77; ++k, ++g_scan_addr) {
    bus.beginTransmission(g_scan_addr);
    if (bus.endTransmission() == 0) {
      Serial.printf(" 0x%02X", g_scan_addr);
      ++g_scan_found;
    }
  }
  if (g_scan_addr <= 0x77) return;
  if (g_scan_found == 0) Serial.print(F(" nothing answered"));
  Serial.println();
  if (g_scan_bus == 1) {
    g_scan_bus = 2;
    g_scan_addr = 0x08;
    g_scan_found = 0;
    Serial.print(F("Wire1 (17/16) IMU   :"));
  } else {
    g_scan_bus = 0;
  }
}

void PrintCal() {
  const float kdeg = (g_k_sign == 0 ? 1 : g_k_sign) * kDegPerCountAbs;
  Serial.printf("cal: c0 %ld  left %ld  right %ld  k %s%.5f deg/count  esign %+d\n", (long)g_c0,
                (long)g_raw_left, (long)g_raw_right, g_k_sign == 0 ? "?" : "", (double)kdeg,
                g_effort_sign);
  if (g_c0 >= 0 && g_raw_left >= 0 && g_k_sign != 0)
    Serial.printf("     left lock %+.2f deg", (double)(steer::RawToRad(g_raw_left, g_c0, kdeg) / kDeg));
  if (g_c0 >= 0 && g_raw_right >= 0 && g_k_sign != 0)
    Serial.printf("   right lock %+.2f deg", (double)(steer::RawToRad(g_raw_right, g_c0, kdeg) / kDeg));
  if (SoftLimitRad() > 0.0f) Serial.printf("   soft limit +-%.2f deg", (double)(SoftLimitRad() / kDeg));
  Serial.println();
  Serial.printf("loop overruns since boot: %lu\n", (unsigned long)g_overruns);
  Serial.printf("gains: kp %.3f  ki %.3f  kd %.4f  emax %.2f   (kp: 1 deg error -> %.3f effort)\n",
                (double)g_loop.g.kp, (double)g_loop.g.ki, (double)g_loop.g.kd, (double)g_loop.g.effort_max,
                (double)(g_loop.g.kp * kDeg));
}

void Save() {
  if (g_armed) {
    Serial.println(F("save only while disarmed"));
    return;
  }
  Saved s{kEeMagic, (int16_t)g_c0, (int16_t)g_raw_left, (int16_t)g_raw_right, (int8_t)g_k_sign,
          (int8_t)g_effort_sign, g_loop.g.kp, g_loop.g.ki, g_loop.g.kd, g_loop.g.effort_max, 0};
  s.check = s.magic ^ (uint32_t)(s.c0 * 31 + s.raw_left * 7 + s.raw_right * 3 + s.k_sign * 5 + s.effort_sign);
  EEPROM.put(kEeAddr, s);
  Saved back;
  EEPROM.get(kEeAddr, back);
  Serial.println(memcmp(&s, &back, sizeof(s)) == 0 ? F("saved to EEPROM (bench area 512)") : F("EEPROM write did NOT verify"));
}

void Load() {
  Saved s;
  EEPROM.get(kEeAddr, s);
  const uint32_t want = s.magic ^ (uint32_t)(s.c0 * 31 + s.raw_left * 7 + s.raw_right * 3 + s.k_sign * 5 + s.effort_sign);
  if (s.magic != kEeMagic || s.check != want) return;
  if (s.c0 < -1 || s.c0 > 4095 || s.k_sign < -1 || s.k_sign > 1 || s.effort_sign < -1 || s.effort_sign > 1) return;
  if (!(s.kp >= 0 && s.kp < 50 && s.ki >= 0 && s.ki < 50 && s.kd >= 0 && s.kd < 5 && s.effort_max > 0 && s.effort_max <= 1)) return;
  g_c0 = s.c0;
  g_raw_left = s.raw_left;
  g_raw_right = s.raw_right;
  g_k_sign = s.k_sign;
  g_effort_sign = s.effort_sign;
  g_loop.g.kp = s.kp;
  g_loop.g.ki = s.ki;
  g_loop.g.kd = s.kd;
  g_loop.g.effort_max = s.effort_max;
}

void SetGate(bool on, const char* why) {
  g_gate = on;
  digitalWriteFast(kPinRelay, on ? HIGH : LOW);
  Serial.printf("[%8lu ms] relay %s (%s)\n", (unsigned long)millis(), on ? "DBW (gate HIGH)" : "STOCK (gate LOW)", why);
}

void SenseTick() {
  const bool s = digitalReadFast(kPinSense);
  if (s == g_sense) return;
  g_sense = s;
  ++g_sense_changes;
  Serial.printf("[%8lu ms] e-stop sense %s\n", (unsigned long)millis(), s ? "LOW -> HIGH (released)" : "HIGH -> LOW (pressed or wire open)");
  if (!s && g_gate) SetGate(false, "auto: e-stop sense low");
}

void Help() {
  Serial.println(F(
      "\nMRider bench -- closed_loop_check (all sensors + steering position loop)\n"
      "WHEELS OFF, current-limited supply, relay DBW, SwA LOW. SPACE or x = disarm now.\n"
      "  status | scan | help\n"
      "  zero              wheels straight -> c0\n"
      "  left / right      wheels at that lock -> k sign, lock angle, soft limit\n"
      "  pulse <e>         open loop |e|<=0.20 for 0.3 s, prints the angle change -> effort sign\n"
      "  esign <+1|-1>     set the effort sign by hand\n"
      "  kp <v> ki <v> kd <v> emax <v>     gains (rad units; kp 1.0 = 0.0175 effort per deg)\n"
      "  arm               close the loop, holding the present angle\n"
      "  sp <deg>          setpoint (left = +)\n"
      "  step <deg>        0 -> +deg -> 0 -> -deg -> 0, 2 s each, prints rise/overshoot/steady\n"
      "  sweep <deg> [period_s]   sine, 3 cycles, prints RMS tracking error\n"
      "  rc on|off         while armed: steering stick = ANGLE, loop stays closed (SwA LOW)\n"
      "  log on|off        200 Hz CSV:  L,t_ms,sp_deg,ang_deg,effort,p,i,d,flags\n"
      "  slog on|off       100 Hz sensor CSV: S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5\n"
      "  relay on|off      relay MUX gate (pin 21): on = DBW, refused while e-stop sense (pin 20) is LOW;\n"
      "                    drops to STOCK by itself when the e-stop is pressed and stays there\n"
      "  save              c0, locks, signs, gains -> EEPROM\n"
      "flags: 1 angle untrusted, 4 at limit, 8 stall, 16 RC stale, 32 MUX on receiver (Layer B)\n"));
  PrintCal();
}

// ------------------------------------------------------------------------------------------
bool ReadyToArm(uint32_t now_ms) {
  if (!g_trust.ok()) { Serial.println(F("refused: angle not trusted (magnet? zero done?)")); return false; }
  if (g_c0 < 0 || g_raw_left < 0 || g_raw_right < 0 || g_k_sign == 0) {
    Serial.println(F("refused: do zero, left, right first")); return false;
  }
  if (g_effort_sign == 0) { Serial.println(F("refused: effort sign unknown -> pulse 0.10 or esign")); return false; }
  if (SoftLimitRad() < 3.0f * kDeg) { Serial.println(F("refused: soft limit < 3 deg -- redo left/right")); return false; }
  if (fabsf(g_ang) > SoftLimitRad()) { Serial.println(F("refused: wheels outside the soft limit")); return false; }
  if (RcFresh(now_ms) && g_ch[4] > kSelSlaveUs) {
    Serial.println(F("refused: CH5 says the MUX is on the receiver (SwA HIGH) -- Teensy pulses would not reach the motor"));
    return false;
  }
  return true;
}

void Arm(uint32_t now_ms) {
  if (g_armed) { Serial.println(F("already armed")); return; }
  if (!ReadyToArm(now_ms)) return;
  g_loop.soft_limit_rad = SoftLimitRad();
  g_loop.Reset(g_ang);
  g_sp = g_loop.ClampSetpoint(g_ang);
  g_armed = true;
  Serial.printf("ARMED, holding %+.2f deg. soft limit +-%.2f deg. SPACE = disarm.\n", (double)(g_sp / kDeg),
                (double)(g_loop.soft_limit_rad / kDeg));
}

void StartStep(float deg) {
  if (!g_armed) { Serial.println(F("arm first")); return; }
  const float lim = (g_loop.soft_limit_rad - 0.5f * kDeg) / kDeg;
  if (fabsf(deg) > lim) { Serial.printf("step clipped to %.1f deg (soft limit)\n", (double)lim); deg = deg > 0 ? lim : -lim; }
  g_sweep = false;
  g_rc_steer = false;
  g_seq[0] = {0.0f, 2.0f};
  g_seq[1] = {deg, 2.0f};
  g_seq[2] = {0.0f, 2.0f};
  g_seq[3] = {-deg, 2.0f};
  g_seq[4] = {0.0f, 2.0f};
  g_seq_n = 5;
  g_seq_i = 0;
  g_seq_t = 0.0f;
  g_meter.Start(g_ang, g_seq[0].sp_deg * kDeg, g_seq[0].hold_s);
  g_sp = g_loop.ClampSetpoint(g_seq[0].sp_deg * kDeg);
  Serial.printf("STEP test +-%.1f deg, 10 s. criteria: rise90 <= 400 ms, overshoot <= 15 %%, steady <= 1.0 deg\n", (double)deg);
}

void ReportStep() {
  const float span = fabsf(g_meter.to_deg() - g_meter.from_deg());
  if (span < 1.0f) {
    Serial.printf("  hold %+.1f deg: steady mean %.2f max %.2f deg %s\n", (double)g_meter.to_deg(),
                  (double)g_meter.ss_mean_deg(), (double)g_meter.ss_max_deg(), g_meter.ss_max_deg() <= 1.0f ? "PASS" : "FAIL");
    return;
  }
  const bool rise_ok = g_meter.rise_s() > 0 && g_meter.rise_s() <= 0.4f;
  const bool os_ok = g_meter.overshoot_pct() <= 15.0f;
  const bool ss_ok = g_meter.ss_max_deg() <= 1.0f;
  Serial.printf("  %+.1f -> %+.1f deg: rise90 %s%.0f ms %s | overshoot %.1f %% %s | steady mean %.2f max %.2f deg %s\n",
                (double)g_meter.from_deg(), (double)g_meter.to_deg(), g_meter.rise_s() < 0 ? ">" : "",
                (double)(g_meter.rise_s() < 0 ? 2000.0f : g_meter.rise_s() * 1000.0f), rise_ok ? "PASS" : "FAIL",
                (double)g_meter.overshoot_pct(), os_ok ? "PASS" : "FAIL", (double)g_meter.ss_mean_deg(),
                (double)g_meter.ss_max_deg(), ss_ok ? "PASS" : "FAIL");
}

void StartSweep(float amp, float period) {
  if (!g_armed) { Serial.println(F("arm first")); return; }
  const float lim = (g_loop.soft_limit_rad - 0.5f * kDeg) / kDeg;
  if (fabsf(amp) > lim) amp = lim;
  if (period < 1.0f) period = 1.0f;
  g_seq_i = -1;
  g_rc_steer = false;
  g_sweep = true;
  g_sweep_amp = amp;
  g_sweep_period = period;
  g_sweep_t = 0.0f;
  g_sweep_sq = 0.0;
  g_sweep_n = 0;
  Serial.printf("SWEEP +-%.1f deg, period %.1f s, %d cycles (criterion: RMS error <= 1.5 deg)\n", (double)amp,
                (double)period, g_sweep_cycles);
}

void StartPulse(float e) {
  if (g_armed) { Serial.println(F("pulse only while disarmed")); return; }
  if (!g_magnet_ok || g_c0 < 0) { Serial.println(F("refused: need a healthy angle and zero first")); return; }
  e = steer::Clamp(e, -kPulseCap, kPulseCap);
  g_pulse_e = e;
  g_pulse_ang0 = g_ang;
  g_pulse_end_ms = millis() + kPulseMs;
  g_pulsing = true;
  WriteSteerRaw(e);
  Serial.printf("PULSE %+.2f (wire) for %lu ms ...\n", (double)e, (unsigned long)kPulseMs);
}

void EndPulse() {
  g_pulsing = false;
  WriteSteerRaw(0.0f);
  const float d = (g_ang - g_pulse_ang0) / kDeg;
  Serial.printf("  angle moved %+.2f deg\n", (double)d);
  if (g_k_sign == 0) Serial.println(F("  (do `left` first: until k has its sign this direction means nothing)"));
  if (fabsf(d) < 0.5f) {
    Serial.println(F("  barely moved: below the driver/motor deadband, no motor power, or MUX on the receiver"));
  } else if (g_k_sign != 0) {
    const int s = ((d > 0) == (g_pulse_e > 0)) ? +1 : -1;
    g_effort_sign = s;
    Serial.printf("  -> effort sign %+d set (save to keep it)\n", s);
  }
}

float ParseNum(const char* s, bool* ok) {
  char* end = nullptr;
  const float v = strtof(s, &end);
  *ok = end != s && isfinite(v);
  return v;
}

void SetGain(const char* name, const char* arg, float* dst, float lo, float hi) {
  bool ok = false;
  const float v = ParseNum(arg, &ok);
  if (!ok || v < lo || v > hi) {
    Serial.printf("%s must be %g..%g\n", name, (double)lo, (double)hi);
    return;
  }
  *dst = v;
  PrintCal();
}

void Command(char* line, uint32_t now_ms) {
  for (char* p = line; *p; ++p) *p = (char)tolower(*p);
  char* cmd = strtok(line, " \t");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  bool ok = false;
  if (!strcmp(cmd, "x") || !strcmp(cmd, "stop")) { Disarm("stop"); if (!g_armed) Serial.println(F("steer 1500 us")); }
  else if (!strcmp(cmd, "help") || !strcmp(cmd, "h") || !strcmp(cmd, "?")) Help();
  else if (!strcmp(cmd, "status") || !strcmp(cmd, "st")) PrintCal();
  else if (!strcmp(cmd, "scan")) Scan();
  else if (!strcmp(cmd, "zero")) {
    if (g_armed) { Serial.println(F("zero only while disarmed")); return; }
    if (!g_magnet_ok) { Serial.println(F("refused: AS5600 not healthy")); return; }
    g_c0 = g_raw;
    g_raw_left = g_raw_right = -1;  // locks are relative to c0: measure them again
    g_trust.Reset();
    Serial.printf("c0 = %ld. Now: left, right.\n", (long)g_c0);
  } else if (!strcmp(cmd, "left") || !strcmp(cmd, "right")) {
    if (g_armed) { Serial.println(F("only while disarmed")); return; }
    if (!g_magnet_ok || g_c0 < 0) { Serial.println(F("refused: need a healthy angle and zero first")); return; }
    int32_t d = g_raw - g_c0;
    while (d > 2047) d -= 4096;
    while (d < -2048) d += 4096;
    if (abs(d) < 23) { Serial.println(F("refused: less than 2 deg from zero -- turn the wheels to the lock")); return; }
    if (cmd[0] == 'l') {
      g_raw_left = g_raw;
      g_k_sign = d > 0 ? +1 : -1;  // left must read +
      Serial.printf("left lock raw %ld -> k sign %+d\n", (long)g_raw, g_k_sign);
    } else {
      g_raw_right = g_raw;
      if (g_k_sign != 0 && ((d > 0 ? +1 : -1) == g_k_sign)) {
        Serial.println(F("WARNING: right lock is on the SAME side as left. Wrong wheel direction or a wrap? Redo."));
        g_raw_right = -1;
        return;
      }
      Serial.printf("right lock raw %ld\n", (long)g_raw);
    }
    g_trust.Reset();
    PrintCal();
  } else if (!strcmp(cmd, "pulse")) {
    const float e = a1 ? ParseNum(a1, &ok) : 0.10f;
    if (a1 && !ok) { Serial.println(F("pulse <effort>, e.g. pulse 0.10")); return; }
    StartPulse(a1 ? e : 0.10f);
  } else if (!strcmp(cmd, "esign")) {
    const float v = a1 ? ParseNum(a1, &ok) : 0;
    if (!ok || (v != 1.0f && v != -1.0f)) { Serial.println(F("esign +1 or esign -1")); return; }
    if (g_armed) { Serial.println(F("only while disarmed")); return; }
    g_effort_sign = (int)v;
    PrintCal();
  } else if (!strcmp(cmd, "kp")) SetGain("kp", a1 ? a1 : "", &g_loop.g.kp, 0.0f, 30.0f);
  else if (!strcmp(cmd, "ki")) SetGain("ki", a1 ? a1 : "", &g_loop.g.ki, 0.0f, 30.0f);
  else if (!strcmp(cmd, "kd")) SetGain("kd", a1 ? a1 : "", &g_loop.g.kd, 0.0f, 2.0f);
  else if (!strcmp(cmd, "emax")) SetGain("emax", a1 ? a1 : "", &g_loop.g.effort_max, 0.05f, 0.8f);
  else if (!strcmp(cmd, "arm")) Arm(now_ms);
  else if (!strcmp(cmd, "sp")) {
    const float v = a1 ? ParseNum(a1, &ok) : 0;
    if (!ok) { Serial.println(F("sp <deg>")); return; }
    if (!g_armed) { Serial.println(F("arm first")); return; }
    g_seq_i = -1;
    g_sweep = false;
    g_rc_steer = false;
    g_sp = g_loop.ClampSetpoint(v * kDeg);
    Serial.printf("sp %+.2f deg%s\n", (double)(g_sp / kDeg), fabsf(g_sp - v * kDeg) > 1e-4f ? " (clipped to the soft limit)" : "");
  } else if (!strcmp(cmd, "step")) {
    const float v = a1 ? ParseNum(a1, &ok) : 10.0f;
    StartStep(a1 && ok ? fabsf(v) : 10.0f);
  } else if (!strcmp(cmd, "sweep")) {
    const float amp = a1 ? ParseNum(a1, &ok) : 8.0f;
    bool ok2 = false;
    const float per = a2 ? ParseNum(a2, &ok2) : 4.0f;
    StartSweep(a1 && ok ? fabsf(amp) : 8.0f, a2 && ok2 ? per : 4.0f);
  } else if (!strcmp(cmd, "log")) {
    g_log = a1 && !strcmp(a1, "on");
    Serial.printf("log %s\n", g_log ? "on (L,t_ms,sp_deg,ang_deg,effort,p,i,d,flags)" : "off");
    if (!g_log && g_log_dropped) Serial.printf("  %lu log lines dropped (host too slow)\n", (unsigned long)g_log_dropped);
    g_log_dropped = 0;
  } else if (!strcmp(cmd, "rc")) {
    const bool on = a1 && !strcmp(a1, "on");
    if (on && !g_armed) { Serial.println(F("arm first")); return; }
    if (on && !RcFresh(now_ms)) { Serial.println(F("refused: no i-BUS frames (receiver on? transmitter on?)")); return; }
    if (on && fabsf(((float)g_ch[0] - 1500.0f) / 500.0f) > 0.1f) { Serial.println(F("refused: centre the steering stick first")); return; }
    g_seq_i = -1;
    g_sweep = false;
    g_rc_steer = on;
    Serial.printf("rc %s\n", on ? "on: CH1 stick = steering angle, release = back to centre. rc off / SPACE to stop." : "off (holding the last angle)");
  } else if (!strcmp(cmd, "slog")) {
    g_slog = a1 && !strcmp(a1, "on");
    Serial.printf("slog %s\n", g_slog ? "on (S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5)" : "off");
  } else if (!strcmp(cmd, "relay") || !strcmp(cmd, "gate")) {
    if (a1 && !strcmp(a1, "on")) {
      if (!g_sense) Serial.println(F("refused: e-stop sense LOW (pressed or wire open)"));
      else SetGate(true, "cmd");
    } else if (a1 && !strcmp(a1, "off")) {
      SetGate(false, "cmd");
    } else {
      Serial.printf("relay %s, e-stop sense %s (relay on|off)\n", g_gate ? "DBW" : "STOCK", g_sense ? "HIGH" : "LOW");
    }
  } else if (!strcmp(cmd, "save")) Save();
  else Serial.printf("unknown: %s (help)\n", cmd);
}

void HandleSerial(uint32_t now_ms) {
  int budget = 64;
  while (budget-- > 0 && Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == ' ' && g_line_n == 0) {  // a lone SPACE disarms at once, without waiting for Enter
      Disarm("space");
      continue;
    }
    if (c == '\r' || c == '\n') {
      g_line[g_line_n] = 0;
      if (g_line_n) Command(g_line, now_ms);
      g_line_n = 0;
    } else if (g_line_n < sizeof(g_line) - 1) {
      g_line[g_line_n++] = c;
    }
  }
}

// ------------------------------------------------------------------------------------------
uint16_t Flags(uint32_t now_ms) {
  uint16_t f = 0;
  if (!g_trust.ok()) f |= 1;
  if (g_out.at_limit) f |= 4;
  if (g_out.stall) f |= 8;
  if (!RcFresh(now_ms)) f |= 16;
  if (RcFresh(now_ms) && g_ch[4] > kSelSlaveUs) f |= 32;
  return f;
}

void ControlTick(uint32_t now_ms) {
  if (g_pulsing) {
    if ((int32_t)(now_ms - g_pulse_end_ms) >= 0 || !g_magnet_ok) EndPulse();
    return;
  }
  if (!g_armed) {
    g_out = steer::LoopOut();
    return;
  }
  // Safety first, every tick (02_steering_design.md 4.4)
  if (!g_trust.ok()) { Disarm("angle untrusted: bus, magnet, range or jump"); return; }
  if (fabsf(g_ang) > g_loop.soft_limit_rad + 1.0f * kDeg) { Disarm("past the soft limit by > 1 deg -- effort sign?"); return; }
  if (RcFresh(now_ms) && g_ch[4] > kSelSlaveUs) { Disarm("MUX on the receiver (CH5 > 1700, Layer B)"); return; }

  // RC stick -> angle (Layer A): the loop stays closed, the stick only moves the setpoint.
  if (g_rc_steer) {
    if (!RcFresh(now_ms)) { Disarm("RC lost (no i-BUS frames for 100 ms)"); return; }
    float x = ((float)g_ch[0] - 1500.0f) / 500.0f;
    x = steer::Clamp(x, -1.0f, 1.0f);
    if (fabsf(x) < 0.05f) x = 0.0f;  // 5 % deadband [POLICY] design 4.2
    // Stick RIGHT (CH1 > 1500) = steer right = negative angle (left = +). If it comes out
    // mirrored on the car, this is the one sign to flip (kRcSteerSign, design 4.2 [MEASURE]).
    g_sp = g_loop.ClampSetpoint(-x * (g_loop.soft_limit_rad - 0.5f * kDeg));
  } else if (g_seq_i >= 0) {
    g_seq_t += kDt;
    if (g_meter.Update(g_ang, kDt)) {
      ReportStep();
      if (++g_seq_i >= g_seq_n) {
        g_seq_i = -1;
        Serial.println(F("STEP test done (still armed, holding 0)"));
      } else {
        g_meter.Start(g_ang, g_seq[g_seq_i].sp_deg * kDeg, g_seq[g_seq_i].hold_s);
        g_sp = g_loop.ClampSetpoint(g_seq[g_seq_i].sp_deg * kDeg);
      }
    }
  } else if (g_sweep) {
    g_sweep_t += kDt;
    if (g_sweep_t >= g_sweep_period * g_sweep_cycles) {
      g_sweep = false;
      g_sp = 0.0f;
      const double rms = g_sweep_n ? sqrt(g_sweep_sq / g_sweep_n) / kDeg : NAN;
      Serial.printf("SWEEP done: RMS error %.2f deg %s (still armed, holding 0)\n", rms, rms <= 1.5 ? "PASS" : "FAIL");
    } else {
      g_sp = g_loop.ClampSetpoint(g_sweep_amp * kDeg * sinf(2.0f * steer::kPi * g_sweep_t / g_sweep_period));
      if (g_sweep_t >= g_sweep_period * 0.5f) {  // skip the first half cycle (start-up transient)
        const double e = g_sp - g_ang;
        g_sweep_sq += e * e;
        ++g_sweep_n;
      }
    }
  }

  g_out = g_loop.Update(g_sp, g_ang, kDt);
  if (g_out.stall) { Disarm("STALL: pushing, not moving, far from the setpoint"); return; }
  WriteSteer(g_out.effort);
}

void Report(uint32_t now_ms) {
  const uint16_t flags = Flags(now_ms);
  if (g_slog && (g_tick & 1u) == 0) {  // 100 Hz
    char buf[96];
    const bool fresh = RcFresh(now_ms);
    const int n = snprintf(buf, sizeof(buf), "S,%lu,%ld,%u,%u,%d,%d,%ld,%d,%u,%u\n", (unsigned long)now_ms,
                           (long)g_raw, g_agc, g_status, g_read_ok ? 1 : 0, g_magnet_ok ? 1 : 0, (long)g_enc.read(),
                           fresh ? 1 : 0, fresh ? g_ch[0] : 0, fresh ? g_ch[4] : 0);
    if (Serial.availableForWrite() > n) Serial.write(buf, n);
    else ++g_log_dropped;
    if ((uint32_t)(now_ms - g_last_line_ms) < 1000u) return;
  }
  if (g_log && g_armed) {
    char buf[96];
    const int n = snprintf(buf, sizeof(buf), "L,%lu,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%u\n", (unsigned long)now_ms,
                           (double)(g_sp / kDeg), (double)(g_ang / kDeg), (double)g_effort_cmd, (double)g_out.p,
                           (double)g_out.i, (double)g_out.d, flags);
    if (Serial.availableForWrite() > n) Serial.write(buf, n);  // never wait for the host
    else ++g_log_dropped;
    if ((uint32_t)(now_ms - g_last_line_ms) < 1000u) return;  // one status line a second while logging
  }
  if (g_scan_bus != 0) return;  // keep the scan result on one line
  if ((uint32_t)(now_ms - g_last_line_ms) < (g_armed ? 250u : 500u)) return;
  g_last_line_ms = now_ms;
  if (Serial.availableForWrite() < 160) return;
  const char* mag = !g_read_ok ? "NO-I2C" : !(g_status & kStatusMD) ? "NO-MAG" : (g_status & kStatusML) ? "WEAK" : (g_status & kStatusMH) ? "STRONG" : "magOK";
  Serial.printf("%s raw %4ld agc %3u | ang %s%+6.2f sp %+6.2f eff %+.3f | enc %6ld | RC ", g_armed ? "ARM" : "---",
                (long)g_raw, g_agc, g_c0 < 0 ? "(nozero)" : "", (double)(isnan(g_ang) ? 0.0f : g_ang / kDeg),
                (double)(g_sp / kDeg), (double)g_effort_cmd, (long)g_enc.read());
  if (RcFresh(now_ms))
    Serial.printf("ch1 %4u ch2 %4u ch5 %4u ch6 %4u", g_ch[0], g_ch[1], g_ch[4], g_ch[5]);
  else
    Serial.print(g_rc_ever ? "LOST" : "none");
  Serial.printf(" | %s flags %u | relay %s estop %s\n", mag, flags, g_gate ? "DBW" : "STOCK", g_sense ? "released" : "LOW");
}

}  // namespace

void setup() {
  // Watchdog first, then outputs -- same order as firmware/mitt_dbw and pwm_effort_check.
  WDT_timings_t cfg;
  cfg.timeout = kWatchdogMs;
  g_wdt.begin(cfg);

  pinMode(kPinRelay, OUTPUT);
  digitalWrite(kPinRelay, LOW);  // STOCK at boot; only `relay on` (sense HIGH) raises it
  pinMode(kPinSense, INPUT_PULLDOWN);  // a broken sense wire must read "stopped"
  g_sense = digitalReadFast(kPinSense);
  pinMode(kPinLoop, OUTPUT);
  analogWriteResolution(kResBits);
  analogWriteFrequency(kPinSteer, kFrameHz);
  analogWriteFrequency(kPinDrive, kFrameHz);
  analogWrite(kPinSteer, Duty(kNeutralUs));
  analogWrite(kPinDrive, Duty(kNeutralUs));  // drive: exactly 1500 us, always

  Wire.begin();
  Wire.setClock(100000);
  Wire1.begin();
  Wire1.setClock(100000);
  g_enc.setInitConfig();
  g_enc.init();
  Serial3.begin(115200);  // i-BUS RX = pin 15
  Serial3.addMemoryForRead(g_rx_mem, sizeof(g_rx_mem));

  Load();
  // NO Serial.begin() and NO wait for the host (Teensy 4: up to 2 s, starves the watchdog).
  g_next_tick_us = micros() + kTickUs;
}

void loop() {
  const uint32_t now_us = micros();
  if ((int32_t)(now_us - g_next_tick_us) < 0) return;
  g_next_tick_us += kTickUs;
  if ((int32_t)(now_us - g_next_tick_us) >= 0) {  // overran: no burst
    g_next_tick_us = now_us + kTickUs;
    ++g_overruns;
  }
  const uint32_t now_ms = millis();
  ++g_tick;

  if (!g_banner && Serial) {
    g_banner = true;
    Help();
  }

  SenseTick();
  ReadAngle(now_us);
  ReadIbus(now_ms);
  HandleSerial(now_ms);
  ControlTick(now_ms);
  ScanTick();
  Report(now_ms);

  g_loop_pin = !g_loop_pin;
  digitalWriteFast(kPinLoop, g_loop_pin);  // scope pin 13: 100 Hz square = 200 Hz loop
  g_wdt.feed();                            // once per completed 5 ms tick
}
