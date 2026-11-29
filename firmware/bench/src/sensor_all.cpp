// Copyright 2026 MRider contributors
// SPDX-License-Identifier: Apache-2.0
//
// Bench: steps 3, 4 and 5 of docs/build/03-electrical.md 3.5.3 in ONE sketch, so the steering angle
// sensor and the drive encoder can be watched together without re-flashing between them.
//
// THIS IS A CONVENIENCE, NOT A REPLACEMENT
// ----------------------------------------
// i2c_scan, as5600_check and quad_count stay separate on purpose: one source file each, no shared
// state, so no sketch can mask another's fault. When a line below looks wrong, flash the matching
// single sketch and trust that one. The checks here are the same checks, copied, not shared:
//
//   step 3  I2C scan on Wire (18/19): 0x36 and nothing else. Runs at start-up and on key 's'.
//   step 4  AS5600: magnet status, AGC (3.3 V board: 40..90, aim 64), raw angle, wrap latch.
//   step 5  Drive encoder on the QDC (A = 0, B = 1): count, 36 per carrier revolution.
//
// KEYS (type in the serial monitor)
//   s  scan the I2C bus again
//   r  clear the AS5600 span and the wrap latch
//   z  zero the encoder count
//
// The IMU is not here. It is on Wire1 (17/16) and has its own sketch, imu_check.

#include <Arduino.h>
#include <QuadEncoder.h>
#include <Wire.h>

namespace {

// --- AS5600 (same numbers as as5600_check.cpp) ---
constexpr uint8_t kAS5600 = 0x36;
constexpr uint32_t kBusHz = 100000;
constexpr uint8_t kRegStatus = 0x0B;
constexpr uint8_t kRegRawHi = 0x0C;
constexpr uint8_t kRegAgc = 0x1A;
constexpr uint8_t kStatusMD = 0x20;  // magnet detected
constexpr uint8_t kStatusML = 0x10;  // too weak  -> gap too large
constexpr uint8_t kStatusMH = 0x08;  // too strong -> gap too small
constexpr uint8_t kAgcLo = 40;
constexpr uint8_t kAgcHi = 90;
constexpr uint8_t kAgcMid = 64;
constexpr int32_t kCounts = 4096;
constexpr int32_t kWrapJump = 2048;

// --- Drive encoder (same numbers as quad_count.cpp) ---
constexpr uint8_t kPinA = 0;
constexpr uint8_t kPinB = 1;
constexpr int32_t kCountsPerRev = 36;  // 18 magnets -> 9 cycles -> x4

constexpr uint32_t kPrintMs = 250;
constexpr uint32_t kHeaderEvery = 20;  // reprint the column guide every N lines

// channel 1, A, B, 0 = no internal pull-up (external 10 k on the board)
QuadEncoder g_enc(1, kPinA, kPinB, 0);

int32_t g_prev = -1;  // -1 = no trustworthy previous angle sample
int32_t g_min = kCounts;
int32_t g_max = -1;
bool g_wrapped = false;

int32_t g_enc_last = 0;
uint32_t g_last_print = 0;
uint32_t g_lines = 0;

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
  Wire.write(kRegRawHi);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kAS5600, (uint8_t)2) != 2) return false;
  const uint8_t hi = (uint8_t)Wire.read();
  const uint8_t lo = (uint8_t)Wire.read();
  *out = ((int32_t)(hi & 0x0F) << 8) | lo;
  return true;
}

void ScanBus() {
  uint8_t found = 0;
  uint8_t last = 0;
  Serial.println(F("--- I2C scan, Wire (SDA 18, SCL 19) ---"));
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", addr);
      found++;
      last = addr;
    }
  }
  if (found == 0) {
    Serial.println(F("FAIL  nothing answered. Meter SDA and SCL to GND: both 3.3 V?"));
  } else if (found == 1 && last == kAS5600) {
    Serial.println(F("PASS  0x36 alone."));
  } else if (found == 1) {
    Serial.printf("FAIL  one device, but it is 0x%02X and not 0x36.\n", last);
  } else {
    Serial.printf("FAIL  %u devices. The design is ONE per bus (IMU belongs on 17/16).\n", found);
  }
  Serial.println();
}

void ResetAngleStats() {
  g_prev = -1;
  g_min = kCounts;
  g_max = -1;
  g_wrapped = false;
}

void PrintGuide() {
  Serial.println(F("STEER raw / deg / AGC / span / gap / wrap        |  DRIVE count / rev / delta"));
}

void HandleKeys() {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == 's') {
      ScanBus();
    } else if (c == 'r') {
      ResetAngleStats();
      Serial.println(F("-- AS5600 span and wrap latch cleared --"));
    } else if (c == 'z') {
      g_enc.write(0);
      g_enc_last = 0;
      Serial.println(F("-- encoder count zeroed --"));
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 4000) {
  }

  Wire.begin();
  Wire.setClock(kBusHz);

  g_enc.setInitConfig();
  g_enc.init();

  Serial.println();
  Serial.println(F("MRider bench -- steering angle sensor + drive encoder, together"));
  Serial.printf("AS5600 on 18/19, AGC target %u..%u (aim %u). Encoder A = %u, B = %u, %ld / rev.\n",
                kAgcLo, kAgcHi, kAgcMid, kPinA, kPinB, (long)kCountsPerRev);
  Serial.println(F("Keys: s = I2C scan, r = clear span/wrap, z = zero encoder"));
  Serial.println();

  ScanBus();
}

void loop() {
  HandleKeys();

  // --- AS5600: sampled every pass so a quick hand turn is not mistaken for a wrap ---
  uint8_t agc = 0, status = 0;
  int32_t raw = 0;
  const bool bus_ok = ReadReg(kRegStatus, &status) && ReadReg(kRegAgc, &agc) && ReadRaw(&raw);
  const bool magnet_ok = bus_ok && (status & kStatusMD) && !(status & kStatusML) &&
                         !(status & kStatusMH);

  if (!magnet_ok) {
    g_prev = -1;  // continuity is broken, or the angle means nothing: do not bridge it
  } else {
    if (g_prev >= 0 && labs(raw - g_prev) > kWrapJump) g_wrapped = true;
    g_prev = raw;
    if (raw < g_min) g_min = raw;
    if (raw > g_max) g_max = raw;
  }

  if ((uint32_t)(millis() - g_last_print) < kPrintMs) {
    delay(2);
    return;
  }
  g_last_print = millis();

  if (g_lines++ % kHeaderEvery == 0) PrintGuide();

  // --- steering half of the line ---
  if (!bus_ok) {
    Serial.print(F("STEER FAIL no answer from 0x36 (press s to scan)        "));
  } else {
    const float deg = (float)raw * 360.0f / (float)kCounts;
    const int32_t span = (g_max >= 0) ? (g_max - g_min) : 0;
    Serial.printf("STEER raw %4ld %6.2f deg  AGC %3u  span %4ld  ", (long)raw, (double)deg, agc,
                  (long)span);
    if (!(status & kStatusMD)) {
      Serial.print(F("NO MAGNET   "));
    } else if (status & kStatusML) {
      Serial.print(F("TOO WEAK    "));
    } else if (status & kStatusMH) {
      Serial.print(F("TOO STRONG  "));
    } else if (agc < kAgcLo) {
      Serial.print(F("gap small   "));
    } else if (agc > kAgcHi) {
      Serial.print(F("gap large   "));
    } else {
      Serial.print(F("GAP OK      "));
    }
    Serial.print(g_wrapped ? F("WRAPPED ") : (magnet_ok ? F("no wrap ") : F("--      ")));
  }

  // --- drive half of the line ---
  const int32_t now = g_enc.read();
  const int32_t delta = now - g_enc_last;
  g_enc_last = now;
  Serial.printf(" |  DRIVE count %6ld (%+6.2f rev)  delta %+3ld  %s\n", (long)now,
                (double)((float)now / (float)kCountsPerRev), (long)delta,
                delta > 0 ? "forward" : (delta < 0 ? "reverse" : "--"));
}
