// PC test, run from the FireBus folder: g++ -std=c++11 -Isrc src/*.cpp extras/test/firebus_sim_test.cpp -o sim && ./sim
#include <cstdio>
#include <cstdlib>
#include "firebus_master.h"
#include "firebus_slave.h"
#include "deadline.h"
using namespace firebus;

#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1);} } while (0)

struct Sim {
  Master m; Slave s[MAX_STATIONS]; bool up[MAX_STATIONS];
  uint64_t us = 1000000; int noisePer10k = 0;
  unsigned presses[MAX_STATIONS] = {0};
  uint32_t ms() const { return (uint32_t)(us / 1000); }

  Sim() {
    for (int a = 0; a < MAX_STATIONS; a++) { m.install(a); boot(a, 100 + a); }
  }
  void boot(int a, uint16_t id) {
    s[a] = Slave(); s[a].begin(a, id);
    s[a].status.caps = CAP_SMOKE | CAP_CO | CAP_LARGE; up[a] = true;
  }
  // push bytes through the (noisy) wire into a fresh decoder
  bool wire(const Frame& in, Frame& out) {
    uint8_t w[MAX_WIRE]; size_t n = encodeFrame(in, w);
    us += n * 87 + TURNAROUND_US;                       // 87 us per byte at 115200 8N1
    Decoder d; bool got = false;
    for (size_t i = 0; i < n; i++) {
      uint8_t b = w[i];
      if (noisePer10k && rand() % 10000 < noisePer10k) b ^= 1 << (rand() % 8);
      if (d.feed(b, out)) got = true;
    }
    return got;
  }
  void step() {
    Frame poll, rx, reply, back;
    CHECK(m.buildPoll(1, 1700000000, poll));
    bool ok = false;
    if (wire(poll, rx)) {
      for (int a = 0; a < MAX_STATIONS; a++)
        if (up[a] && s[a].onFrame(rx, ms(), reply) && wire(reply, back)) ok = m.onFrame(back, ms());
    }
    if (!ok) { us += REPLY_TIMEOUT_MS * 1000; m.onTimeout(ms()); }
    for (int a = 0; a < MAX_STATIONS; a++) {
      if (up[a]) s[a].tick(ms());
      if (m.st[a].evPress) { presses[a]++; m.st[a].evPress = false; }
    }
  }
  void run(uint32_t forMs) { uint32_t end = ms() + forMs; while ((int32_t)(ms() - end) < 0) step(); }
  template <class F> uint32_t until(F cond, uint32_t limitMs = 10000) {
    uint32_t t0 = ms();
    while (!cond()) { step(); CHECK(ms() - t0 < limitMs); }
    return ms() - t0;
  }
  bool allOnline() { for (auto& x : m.st) if (!x.online) return false; return true; }
};

// Everything again, straddling the 32-bit millisecond rollover (49.7 days)
static void rollover() {
  uint32_t d = deadlineAfter(0xFFFFFF00u, 1000);                    // ends after the wrap
  CHECK(deadlinePending(d, 0xFFFFFF00u) && deadlinePending(d, 0xFFFFFFFFu));
  CHECK(deadlinePending(d, 743) && !deadlinePending(d, 744) && d == 0);
  CHECK(!deadlinePending(d, 0x90000000u));                          // stays expired for ever
  CHECK(deadlineAfter(0xFFFFFFFFu, 1) != 0);

  Sim x;
  x.us = (0x100000000ULL - 3000) * 1000ULL;
  x.until([&] { return x.allOnline(); });
  x.m.setSounder(2, true); x.up[3] = false;
  x.run(6000);                                                      // crosses the wrap
  CHECK(x.ms() < 10000);
  CHECK(x.m.st[2].online && x.m.st[2].confirmed() && x.s[2].tick(x.ms()).sounder);
  CHECK(!x.m.st[3].online);
  x.up[3] = true; x.until([&] { return x.m.st[3].confirmed(); }, 500);
  printf("rollover: passed\n");
}

int main() {
  srand(1);
  rollover();
  { // framing: round trip with zeros, and every single-bit / double-bit error rejected
    Frame f; f.dst = 0; f.src = MASTER_ADDR; f.type = FRAME_POLL; f.seq = 0; f.len = POLL_LEN;
    memset(f.payload, 0, sizeof f.payload);
    uint8_t w[MAX_WIRE]; size_t n = encodeFrame(f, w);
    Frame g; Decoder d; bool got = false;
    for (size_t i = 0; i < n; i++) got |= d.feed(w[i], g);
    CHECK(got && g.len == POLL_LEN && g.src == MASTER_ADDR);
    unsigned accepted = 0;
    for (size_t i = 8; i < (n - 1) * 8; i++)
      for (size_t j = i; j < (n - 1) * 8; j++) {
        uint8_t c[MAX_WIRE]; memcpy(c, w, n);
        c[i / 8] ^= 1 << (i % 8); if (j != i) c[j / 8] ^= 1 << (j % 8);
        Decoder dd; Frame h;
        for (size_t k = 0; k < n; k++)
          if (dd.feed(c[k], h) && (h.len != f.len || h.seq != f.seq || h.dst != f.dst ||
              memcmp(h.payload, f.payload, f.len))) accepted++;
      }
    CHECK(accepted == 0);
    printf("framing: poll=%zu bytes on wire, no corrupted frame accepted\n", n);
  }
  Sim x;
  printf("all 9 online after %u ms\n", x.until([&] { return x.allOnline(); }));
  uint32_t t0 = x.ms(); unsigned c0 = x.m.st[0].okCount; x.run(5000);
  printf("cycle, 9 online: %.1f ms\n", (x.ms() - t0) / double(x.m.st[0].okCount - c0));

  x.m.setSounder(3, true); x.m.setLed(3, LED_BLINK);
  printf("command confirmed in %u ms\n", x.until([&] { return x.m.st[3].confirmed(); }));
  CHECK(x.s[3].tick(x.ms()).sounder);

  x.up[3] = false;
  printf("offline detected in %u ms\n", x.until([&] { return !x.m.st[3].online; }));
  CHECK(!x.m.pulseSmokeReset(3));
  x.boot(3, 999);
  printf("reconnect + resync in %u ms\n",
         x.until([&] { return x.m.st[3].confirmed() && x.s[3].tick(x.ms()).sounder; }));
  CHECK(x.s[3].tick(x.ms()).led == LED_BLINK);

  // 8 of 9 gone: the survivor keeps its link and fast cycle
  for (int a = 1; a < MAX_STATIONS; a++) x.up[a] = false;
  x.run(5000);
  CHECK(x.m.st[0].online && x.s[0].tick(x.ms()).synced);
  c0 = x.m.st[0].okCount; t0 = x.ms(); x.run(5000);
  printf("cycle, 1 online 8 offline: %.1f ms\n", (x.ms() - t0) / double(x.m.st[0].okCount - c0));
  x.boot(5, 55);
  printf("1 of 8 offline returns in %u ms\n", x.until([&] { return x.m.st[5].online; }));
  for (int a = 1; a < MAX_STATIONS; a++) x.boot(a, 200 + a);
  x.until([&] { return x.allOnline(); }); x.run(200);

  // one-shot commands run exactly once
  CHECK(x.m.pulseCoReset(2));
  x.until([&] { return x.s[2].tick(x.ms()).coRelay; });
  x.run(1500); CHECK(!x.s[2].tick(x.ms()).coRelay);

  // silence button: delivered once; stale press from before an outage ignored
  x.s[4].silencePressed(); x.run(500); CHECK(x.presses[4] == 1);
  x.up[4] = false; x.s[4].silencePressed(); x.run(2000); x.up[4] = true; x.run(500);
  CHECK(x.presses[4] == 1);

  // fail-safe on loss of the controller
  x.m.setSmokeHold(6, true); x.run(200); CHECK(x.s[6].tick(x.ms()).smokeRelay);
  CHECK(!x.s[6].tick(x.ms() + LINK_TIMEOUT_MS).smokeRelay);
  x.run(200);

  // 45 minute limit is not extended by repeated polls
  x.run(SMOKE_HOLD_MAX_MS + 1000);
  CHECK(!x.s[6].tick(x.ms()).smokeRelay);
  CHECK(x.m.st[6].status.outputs & OUT_FAILSAFE_TRIPPED);
  CHECK(x.allOnline());

  // noisy line: about 1 damaged byte in 200
  x.noisePer10k = 50;
  unsigned long ok0 = 0, bad0 = 0;
  for (auto& s : x.m.st) { s.evOffline = false; ok0 += s.okCount; bad0 += s.failCount; }
  unsigned drops = 0;
  for (int i = 0; i < 100000; i++) {
    x.step();
    for (auto& s : x.m.st) { if (s.evOffline) drops++; s.evOffline = false; }
    if (i % 5000 == 0) x.m.setLed(1, (i / 5000) % 2 ? LED_ON : LED_OFF);
  }
  x.until([&] { return x.m.st[1].confirmed(); });
  unsigned long ok = 0, bad = 0;
  for (auto& s : x.m.st) { ok += s.okCount; bad += s.failCount; }
  printf("noise run: %.0f%% of exchanges failed, false offline events=%u\n",
         100.0 * (bad - bad0) / (ok - ok0 + bad - bad0), drops);
  CHECK(drops == 0);
  printf("ALL PASSED\n");
  return 0;
}
