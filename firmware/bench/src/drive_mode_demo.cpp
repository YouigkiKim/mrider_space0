// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Bench / demo: WHO DRIVES THE MOTORS right now, on one live stream -- relay gate (pin 21),
// E-stop sense (pin 20) and the receiver's i-BUS (pin 15). tools/drive_mode_live.py shows it.
// WHEELS OFF for the first runs.
//
// WHAT IT SHOWS
// -------------
// The authority chain of docs/design/dbw.md §10.3 / §11 and 02_steering_design.md §4.2:
//   gate LOW  (boot default)          relays at STOCK -> the car's own ECU drives (its remote/pedals)
//   gate HIGH + SwA HIGH (CH5 > 1700) relays at DBW, signal MUX on the receiver -> transmitter drives
//                                     the MDDS30 directly (Layer B, "송신기 수동": CH1 steer, CH2 drive)
//   gate HIGH + SwA LOW  (CH5 ~1000)  relays at DBW, signal MUX on the Teensy -> pins 2/3, which this
//                                     sketch holds at exactly 1500 us = stop (Layer A, nothing moves)
//   E-stop pressed                    NC1 opens K0 (traction power off for BOTH ECU and MDDS30), NC2
//                                     drops the relay coils (hardware, not this sketch); sense goes LOW
//                                     and this sketch drops the gate in the same pass. Releasing the
//                                     button does NOT raise the gate again: only `g` does.
//                                     ("hardware owns stopping, firmware owns not restarting by accident")
// This sketch never moves a motor itself: pins 2/3 are 1500 us from setup() on, forever.
//
// WIRING (signal board, docs/build/04-firmware.md pin table)
//   pin 2   steer pulse -> signal MUX master CH1 -> MDDS30 RC1      held at 1500 us, 50 Hz
//   pin 3   drive pulse -> signal MUX master CH2 -> MDDS30 RC2      held at 1500 us, 50 Hz
//   pin 15  Serial3 RX  <- FS-iA6B i-BUS (115200 8N1, idle level metered first, see ibus_monitor)
//   pin 20  E-stop sense <- relay-coil supply through the divider   INPUT_PULLDOWN: open wire = LOW
//   pin 21  relay gate  -> relay-driver board (K1-K4)               LOW = STOCK, HIGH = DBW
//   pin 13  on-board LED mirrors the gate (lit = DBW)
//
// KEYS (single bytes, no Enter needed):  g = gate HIGH (refused while sense is LOW)   x = gate LOW
// Everything else is ignored.
//
// SERIAL PROTOCOL (tools/drive_mode_live.py parses exactly this), newline-terminated ASCII:
//   # <free text>                                    boot / info lines
//   ST,t_ms,sense,gate,ch1,ch2,ch5,ch6,rc_age_ms,rc_ok,rc_bad,sense_transitions,bounces   every 100 ms
//       sense/gate 1|0; ch* = last valid i-BUS value in us (0 = no valid frame yet); rc_age_ms = ms
//       since the last valid frame (65535 = none yet, capped); rc_ok/rc_bad = valid/checksum-failed frames
//   EV,t_ms,code,text                                the moment it happens; text has no commas
//       SENSE_LOW SENSE_HIGH GATE_HIGH GATE_LOW_CMD GATE_LOW_AUTO REFUSED BOUNCE RC_LOST RC_BACK BOOT
// Output is written only while a host holds the port open (DTR) and only when the USB buffer has
// room -- the loop never waits for the host. Lines that did not fit are counted ("# dropped").
//
// PACING: 1 ms tick (sense, i-BUS, keys); the WDT_T4 watchdog (WDT3, 250 ms) is fed once every 5th
// tick, i.e. every 5 ms -- the cadence proven on this board (pwm_effort_check / closed_loop_check:
// WDT_T4 turns window mode on, a refresh that comes too soon resets the chip). A hang -> reset ->
// gate LOW at boot. NO Serial.begin(): on Teensy 4 it blocks up to 2 s; USB CDC needs no begin().
//
// The decision code (i-BUS parser, sense/gate rules, RC loss, status line) is plain C++ above the
// Arduino part, so test/test_drive_mode_demo.cpp compiles it with g++ on the PC.

#include <stdint.h>
#include <stdio.h>

namespace dmd {

constexpr uint32_t kBounceMs = 20;
constexpr uint32_t kRcLostMs = 500;
constexpr uint32_t kStatusMs = 100;

// ---- i-BUS: 32 bytes, 0x20 0x40, 14 x uint16 LE, checksum uint16 LE = 0xFFFF - sum(bytes 0..29)
uint16_t IbusChecksum(const uint8_t* frame) {
  uint16_t sum = 0xFFFF;
  for (int i = 0; i < 30; ++i) sum = (uint16_t)(sum - frame[i]);
  return sum;
}

struct Ibus {
  uint8_t buf[32] = {0};
  uint8_t idx = 0;
  uint16_t ch[14] = {0};  // last VALID values; 0 until the first good frame
  uint32_t ok = 0, bad = 0;

  // Feed one byte; true when it completed a frame with a good checksum.
  bool Feed(uint8_t b) {
    if (idx == 0) {
      if (b == 0x20) buf[idx++] = b;
      return false;
    }
    if (idx == 1) {
      if (b == 0x40) buf[idx++] = b;
      else idx = (b == 0x20) ? 1 : 0;  // resync on the header
      return false;
    }
    buf[idx++] = b;
    if (idx < 32) return false;
    idx = 0;
    if (IbusChecksum(buf) != (uint16_t)(buf[30] | (buf[31] << 8))) {
      ++bad;
      return false;
    }
    for (int c = 0; c < 14; ++c) ch[c] = (uint16_t)((buf[2 + 2 * c] | (buf[3 + 2 * c] << 8)) & 0x0FFF);
    ++ok;
    return true;
  }
};

using EmitFn = void (*)(uint32_t t_ms, const char* code, const char* text);
using GatePinFn = void (*)(bool high);

// Sense / gate / RC-link state. Every gate change goes through gate_pin() BEFORE its event is
// emitted, so the pin is already low when the line "GATE_LOW_AUTO" leaves.
struct Core {
  EmitFn emit = nullptr;
  GatePinFn gate_pin = nullptr;

  bool sense = false;  // pin 20 level as last seen
  bool gate = false;   // pin 21 as last written
  uint32_t last_change_ms = 0;
  uint32_t transitions = 0, bounces = 0;

  Ibus ibus;
  bool rc_ever = false, rc_lost = false;
  uint32_t rc_last_ms = 0;

  char text[64];

  void Begin(uint32_t now_ms, bool sense0) {
    sense = sense0;
    last_change_ms = now_ms;
    SetGate(false);
  }

  void SetGate(bool high) {
    gate = high;
    if (gate_pin) gate_pin(high);
  }

  void Emit(uint32_t t, const char* code, const char* txt) {
    if (emit) emit(t, code, txt);
  }

  // Call every pass with the pin 20 level.
  void Sense(uint32_t now_ms, bool level) {
    if (level != sense) {
      const uint32_t held = now_ms - last_change_ms;
      const bool bounce = held < kBounceMs;
      ++transitions;
      if (bounce) ++bounces;
      sense = level;
      last_change_ms = now_ms;
      // Pin first, words after: the drop is in this same pass, before any line is written.
      const bool drop = !level && gate;
      if (drop) SetGate(false);
      snprintf(text, sizeof(text), "%s after %lu ms", level ? "released or supply back" : "pressed or wire open",
               (unsigned long)held);
      Emit(now_ms, level ? "SENSE_HIGH" : "SENSE_LOW", text);
      if (bounce) {
        snprintf(text, sizeof(text), "change %lu ms after the previous one", (unsigned long)held);
        Emit(now_ms, "BOUNCE", text);
      }
      if (drop) Emit(now_ms, "GATE_LOW_AUTO", "sense LOW -> relays STOCK");
    } else if (!sense && gate) {
      // Cannot happen (g is refused while LOW, the edge drops it) -- kept as an invariant.
      SetGate(false);
      Emit(now_ms, "GATE_LOW_AUTO", "sense LOW -> relays STOCK");
    }
  }

  // One byte from the host. Only `g` can ever raise the gate, and only with sense HIGH.
  void Key(uint32_t now_ms, int c) {
    if (c == 'g') {
      if (!sense) {
        Emit(now_ms, "REFUSED", "sense LOW (E-stop pressed or wire open) - gate stays LOW");
        return;
      }
      const bool was = gate;
      SetGate(true);
      Emit(now_ms, "GATE_HIGH", was ? "already HIGH - relays DBW" : "relays DBW");
    } else if (c == 'x') {
      const bool was = gate;
      SetGate(false);
      Emit(now_ms, "GATE_LOW_CMD", was ? "relays STOCK" : "already LOW - relays STOCK");
    }
  }

  void RcByte(uint32_t now_ms, uint8_t b) {
    if (!ibus.Feed(b)) return;
    if (rc_lost) {
      rc_lost = false;
      snprintf(text, sizeof(text), "frames again after %lu ms", (unsigned long)(now_ms - rc_last_ms));
      Emit(now_ms, "RC_BACK", text);
    }
    rc_ever = true;
    rc_last_ms = now_ms;
  }

  void RcCheck(uint32_t now_ms) {
    if (rc_ever && !rc_lost && (uint32_t)(now_ms - rc_last_ms) >= kRcLostMs) {
      rc_lost = true;
      Emit(now_ms, "RC_LOST", "no valid i-BUS frame for 500 ms");
    }
  }

  uint32_t RcAgeMs(uint32_t now_ms) const {
    if (!rc_ever) return 65535u;
    const uint32_t age = now_ms - rc_last_ms;
    return age > 65535u ? 65535u : age;
  }

  int FormatStatus(char* out, size_t n, uint32_t now_ms) const {
    return snprintf(out, n, "ST,%lu,%d,%d,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu\n", (unsigned long)now_ms, sense ? 1 : 0,
                    gate ? 1 : 0, (unsigned)ibus.ch[0], (unsigned)ibus.ch[1], (unsigned)ibus.ch[4],
                    (unsigned)ibus.ch[5], (unsigned long)RcAgeMs(now_ms), (unsigned long)ibus.ok,
                    (unsigned long)ibus.bad, (unsigned long)transitions, (unsigned long)bounces);
  }
};

}  // namespace dmd

#ifndef DRIVE_MODE_DEMO_HOST_TEST  // ---------------- Teensy part ----------------

#include <Arduino.h>
#include <Watchdog_t4.h>

namespace {

constexpr uint8_t kPinPwmSteer = 2;
constexpr uint8_t kPinPwmDrive = 3;
constexpr uint8_t kPinLed = 13;
constexpr uint8_t kPinSense = 20;
constexpr uint8_t kPinGate = 21;

constexpr float kFrameHz = 50.0f;
constexpr uint8_t kResBits = 15;
constexpr float kNeutralUs = 1500.0f;

constexpr uint32_t kTickUs = 1000;      // 1 kHz: sense, i-BUS, keys
constexpr uint32_t kFeedEveryTicks = 5; // watchdog fed every 5 ms (see header)
constexpr uint32_t kWatchdogMs = 250;   // = mitt_config.h kWatchdogMs

WDT_T4<WDT3> g_wdt;
dmd::Core g_core;
uint8_t g_rx_mem[512];

uint32_t g_boot_ms = 0;
uint32_t g_next_tick_us = 0;
uint32_t g_tick = 0;
uint32_t g_last_status_ms = 0;
uint32_t g_overruns = 0;
uint32_t g_dropped = 0;
bool g_host = false;      // a host holds the port open (DTR)
bool g_boot_sent = false;

uint32_t Duty(float us) { return (uint32_t)lroundf(us * kFrameHz * (float)(1u << kResBits) / 1e6f); }

void GatePin(bool high) {
  digitalWriteFast(kPinGate, high ? HIGH : LOW);
  digitalWriteFast(kPinLed, high ? HIGH : LOW);
}

// Never waits: no host -> nothing written; no room -> counted as dropped.
void WriteLine(const char* s, int n) {
  if (!g_host || n <= 0) return;
  if (Serial.availableForWrite() > n) Serial.write(s, n);
  else ++g_dropped;
}

void Info(const char* s) {
  char buf[128];
  const int n = snprintf(buf, sizeof(buf), "# %s\n", s);
  WriteLine(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
}

void EmitSerial(uint32_t t_ms, const char* code, const char* text) {
  char buf[128];
  const int n = snprintf(buf, sizeof(buf), "EV,%lu,%s,%s\n", (unsigned long)t_ms, code, text);
  WriteLine(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
}

void Banner() {
  Info("MRider bench -- drive_mode_demo: relay gate (21) + E-stop sense (20) + i-BUS (15)");
  Info("gate LOW = STOCK (car ECU drives)   gate HIGH = DBW (MDDS30)   E-stop = sense LOW");
  Info("DBW: SwA HIGH (CH5 > 1700) = transmitter drives / SwA LOW = Teensy 1500 us (stop)");
  Info("pins 2/3 held at exactly 1500 us. keys: g = gate HIGH (refused while sense LOW)  x = gate LOW");
  Info("ST,t_ms,sense,gate,ch1,ch2,ch5,ch6,rc_age_ms,rc_ok,rc_bad,sense_transitions,bounces");
  char buf[96];
  snprintf(buf, sizeof(buf), "booted at %lu ms  now sense %s gate %s  loop overruns %lu", (unsigned long)g_boot_ms,
           g_core.sense ? "HIGH" : "LOW", g_core.gate ? "HIGH" : "LOW", (unsigned long)g_overruns);
  Info(buf);
}

}  // namespace

void setup() {
  // FIRST: relays at STOCK.
  digitalWriteFast(kPinGate, LOW);
  pinMode(kPinGate, OUTPUT);
  digitalWriteFast(kPinGate, LOW);
  pinMode(kPinLed, OUTPUT);
  digitalWriteFast(kPinLed, LOW);

  // Pulses: exactly 1500 us at 50 Hz on both channels, for the whole run.
  analogWriteResolution(kResBits);
  analogWriteFrequency(kPinPwmSteer, kFrameHz);
  analogWriteFrequency(kPinPwmDrive, kFrameHz);
  analogWrite(kPinPwmSteer, Duty(kNeutralUs));
  analogWrite(kPinPwmDrive, Duty(kNeutralUs));

  pinMode(kPinSense, INPUT_PULLDOWN);

  Serial3.begin(115200);  // i-BUS RX = pin 15
  Serial3.addMemoryForRead(g_rx_mem, sizeof(g_rx_mem));

  // NO Serial.begin(): on Teensy 4 it blocks up to 2 s waiting for a host (usb_serial.h).

  WDT_timings_t cfg;
  cfg.timeout = kWatchdogMs;  // milliseconds for WDT3
  g_wdt.begin(cfg);

  g_core.emit = EmitSerial;
  g_core.gate_pin = GatePin;
  g_boot_ms = millis();
  g_core.Begin(g_boot_ms, digitalReadFast(kPinSense));
  g_last_status_ms = g_boot_ms;
  g_next_tick_us = micros() + kTickUs;  // first feed well after the watchdog is armed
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

  // Host attach / detach. Lines are only written while a host holds the port.
  const bool host = (bool)Serial;
  if (host && !g_host) {
    g_host = true;
    Banner();
    if (!g_boot_sent) {
      g_boot_sent = true;
      char buf[64];
      snprintf(buf, sizeof(buf), "reset - gate LOW STOCK - sense %s at boot", g_core.sense ? "HIGH" : "LOW");
      EmitSerial(g_boot_ms, "BOOT", buf);
    }
  } else if (!host) {
    g_host = false;
  }

  // 1. E-stop sense, every pass. A LOW edge drops the gate here, before anything else runs.
  g_core.Sense(now_ms, digitalReadFast(kPinSense));

  // 2. i-BUS, non-blocking (~11.5 bytes arrive per ms; 64 is plenty and bounds the pass).
  for (int budget = 64; budget > 0 && Serial3.available() > 0; --budget) {
    g_core.RcByte(now_ms, (uint8_t)Serial3.read());
  }
  g_core.RcCheck(now_ms);

  // 3. Keys.
  for (int budget = 16; budget > 0 && Serial.available() > 0; --budget) {
    g_core.Key(now_ms, Serial.read());
  }

  // 4. Status, every 100 ms.
  if ((uint32_t)(now_ms - g_last_status_ms) >= dmd::kStatusMs) {
    g_last_status_ms = now_ms;
    if (g_dropped && g_host && Serial.availableForWrite() > 200) {
      char buf[64];
      snprintf(buf, sizeof(buf), "dropped %lu lines (host too slow)", (unsigned long)g_dropped);
      g_dropped = 0;
      Info(buf);
    }
    char buf[128];
    const int n = g_core.FormatStatus(buf, sizeof(buf), now_ms);
    WriteLine(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
  }

  if ((g_tick % kFeedEveryTicks) == 0) g_wdt.feed();  // every 5 ms, never in a tight loop
}

#endif  // DRIVE_MODE_DEMO_HOST_TEST
