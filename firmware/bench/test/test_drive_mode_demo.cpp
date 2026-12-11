// PC test of the drive_mode_demo decision code (i-BUS parser, sense/gate rules, RC loss, status line).
// No Teensy needed:
//   cd firmware/bench/test && mkdir -p .host_build
//   g++ -std=c++17 -Wall -Wextra -Werror -O1 -o .host_build/test_drive_mode_demo test_drive_mode_demo.cpp
//   ./.host_build/test_drive_mode_demo
#define DRIVE_MODE_DEMO_HOST_TEST
#include "../src/drive_mode_demo.cpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

int g_fail = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    if (!(c)) {                                                     \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c);      \
      ++g_fail;                                                     \
    }                                                               \
  } while (0)

std::vector<std::string> g_log;  // "PIN1"/"PIN0" and "EV <code> <t>" in call order
void Emit(uint32_t t, const char* code, const char* text) {
  CHECK(std::strchr(text, ',') == nullptr);  // protocol: no commas in text
  g_log.push_back(std::string("EV ") + code + " " + std::to_string(t));
}
void Pin(bool high) { g_log.push_back(high ? "PIN1" : "PIN0"); }

std::vector<uint8_t> Frame(const uint16_t ch[14]) {
  std::vector<uint8_t> f(32);
  f[0] = 0x20;
  f[1] = 0x40;
  for (int c = 0; c < 14; ++c) {
    f[2 + 2 * c] = (uint8_t)(ch[c] & 0xFF);
    f[3 + 2 * c] = (uint8_t)(ch[c] >> 8);
  }
  uint32_t sum = 0;
  for (int i = 0; i < 30; ++i) sum += f[i];
  const uint16_t ck = (uint16_t)(0xFFFF - sum);  // independent of IbusChecksum()
  f[30] = (uint8_t)(ck & 0xFF);
  f[31] = (uint8_t)(ck >> 8);
  return f;
}

void TestIbus() {
  dmd::Ibus p;
  uint16_t ch[14];
  for (int c = 0; c < 14; ++c) ch[c] = (uint16_t)(1000 + 50 * c);
  ch[4] = 2000;
  auto f = Frame(ch);
  CHECK(dmd::IbusChecksum(f.data()) == (uint16_t)(f[30] | (f[31] << 8)));

  // garbage, a lone 0x20 and "0x20 0x20 0x40" before a good frame: must resync
  const uint8_t junk[] = {0x00, 0x40, 0x20, 0x13, 0x55, 0x20};
  int good = 0;
  for (uint8_t b : junk) good += p.Feed(b);
  for (uint8_t b : f) good += p.Feed(b);
  CHECK(good == 1);
  CHECK(p.ok == 1 && p.bad == 0);
  CHECK(p.ch[0] == 1000 && p.ch[1] == 1050 && p.ch[4] == 2000 && p.ch[5] == 1250 && p.ch[13] == 1650);

  // corrupted channel byte -> bad checksum, last good values kept
  auto g = f;
  g[2] ^= 0x01;
  for (uint8_t b : g) good += p.Feed(b);
  CHECK(good == 1 && p.bad == 1 && p.ch[0] == 1000);

  // fresh parser: channels are 0 until the first good frame
  dmd::Ibus q;
  for (uint8_t b : g) q.Feed(b);
  CHECK(q.ch[0] == 0 && q.ok == 0 && q.bad == 1);
}

void TestGate() {
  dmd::Core c;
  c.emit = Emit;
  c.gate_pin = Pin;
  g_log.clear();
  c.Begin(0, true);
  CHECK(!c.gate && g_log.size() == 1 && g_log[0] == "PIN0");  // boot: gate LOW
  g_log.clear();

  for (uint32_t t = 1; t < 100; ++t) c.Sense(t, true);
  CHECK(g_log.empty() && c.transitions == 0);

  c.Key(100, 'g');
  CHECK(c.gate && g_log.size() == 2 && g_log[0] == "PIN1" && g_log[1] == "EV GATE_HIGH 100");
  g_log.clear();

  c.Key(101, 'q');  // ignored
  c.Key(101, 'G');
  CHECK(g_log.empty() && c.gate);

  // Press: pin drops in the same call, BEFORE any line
  c.Sense(500, false);
  CHECK(!c.gate);
  CHECK(g_log.size() == 3 && g_log[0] == "PIN0" && g_log[1] == "EV SENSE_LOW 500" && g_log[2] == "EV GATE_LOW_AUTO 500");
  CHECK(c.transitions == 1 && c.bounces == 0);
  g_log.clear();

  // g while LOW -> refused, no pin write
  c.Key(600, 'g');
  CHECK(!c.gate && g_log.size() == 1 && g_log[0] == "EV REFUSED 600");
  g_log.clear();

  // Release: sense HIGH, gate stays LOW (no restart by itself)
  c.Sense(1000, true);
  for (uint32_t t = 1001; t < 3000; ++t) c.Sense(t, true);
  CHECK(!c.gate && g_log.size() == 1 && g_log[0] == "EV SENSE_HIGH 1000");
  g_log.clear();

  // x while LOW: still reported
  c.Key(3000, 'x');
  CHECK(!c.gate && g_log.size() == 2 && g_log[0] == "PIN0" && g_log[1] == "EV GATE_LOW_CMD 3000");
  g_log.clear();

  // Bounce: press at 4000, back at 4005 (< 20 ms), gate HIGH before
  c.Key(3500, 'g');
  g_log.clear();
  c.Sense(4000, false);
  c.Sense(4005, true);
  c.Sense(4024, false);  // 19 ms -> bounce
  c.Sense(4044, true);   // 20 ms -> not a bounce
  CHECK(c.bounces == 2 && c.transitions == 6);
  CHECK(!c.gate);
  const std::vector<std::string> want = {"PIN0",           "EV SENSE_LOW 4000", "EV GATE_LOW_AUTO 4000",
                                         "EV SENSE_HIGH 4005", "EV BOUNCE 4005",   "EV SENSE_LOW 4024",
                                         "EV BOUNCE 4024", "EV SENSE_HIGH 4044"};
  CHECK(g_log == want);
}

void TestRc() {
  dmd::Core c;
  c.emit = Emit;
  c.gate_pin = Pin;
  c.Begin(0, true);
  g_log.clear();
  CHECK(c.RcAgeMs(5) == 65535u);
  c.RcCheck(10000);  // never had frames -> no RC_LOST
  CHECK(g_log.empty());

  uint16_t ch[14];
  for (int k = 0; k < 14; ++k) ch[k] = 1500;
  auto f = Frame(ch);
  for (uint8_t b : f) c.RcByte(10000, b);
  CHECK(c.RcAgeMs(10010) == 10);
  c.RcCheck(10499);
  CHECK(g_log.empty());
  c.RcCheck(10500);
  CHECK(g_log.size() == 1 && g_log[0] == "EV RC_LOST 10500");
  c.RcCheck(10600);  // once only
  CHECK(g_log.size() == 1);
  for (uint8_t b : f) c.RcByte(11000, b);
  CHECK(g_log.size() == 2 && g_log[1] == "EV RC_BACK 11000");
  CHECK(c.RcAgeMs(11000 + 70000) == 65535u);

  char buf[128];
  c.Key(11050, 'g');
  const int n = c.FormatStatus(buf, sizeof(buf), 11100);
  CHECK(n > 0 && std::strcmp(buf, "ST,11100,1,1,1500,1500,1500,1500,100,2,0,0,0\n") == 0);
  if (std::strcmp(buf, "ST,11100,1,1,1500,1500,1500,1500,100,2,0,0,0\n") != 0) std::printf("got: %s", buf);
}

}  // namespace

int main() {
  TestIbus();
  TestGate();
  TestRc();
  if (g_fail) {
    std::printf("%d check(s) FAILED\n", g_fail);
    return 1;
  }
  std::printf("drive_mode_demo host tests: all passed\n");
  return 0;
}
