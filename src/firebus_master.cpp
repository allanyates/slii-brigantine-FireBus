#include "firebus_master.h"

namespace firebus {

bool Master::buildPoll(uint32_t timeValid, uint32_t epoch, Frame& f) {
  if (pending_ == NO_ADDR) pending_ = pickNext();
  if (pending_ == NO_ADDR) return false;
  StationLink& s = st[pending_];
  PollData d = s.want;
  if (!s.online) d.flags |= PF_SYNC;
  if (timeValid) { d.flags |= PF_TIME_VALID; d.epoch = epoch; }
  f.dst = pending_; f.src = MASTER_ADDR; f.type = FRAME_POLL; f.seq = ++seq_; f.len = POLL_LEN;
  packPoll(d, f.payload);
  return true;
}

bool Master::onFrame(const Frame& f, uint32_t now) {
  StatusData d;
  if (pending_ == NO_ADDR || f.dst != MASTER_ADDR || f.src != pending_ || f.seq != seq_ ||
      !unpackStatus(f, d)) return false;
  StationLink& s = st[pending_];
  bool rebooted = s.online && d.bootId != s.status.bootId;
  if (!s.online) {
    s.online = true;
    s.evOnline = true;              // presses made while offline are stale: adopt, don't act
    next_ = pending_;               // poll again at once: confirms and applies without PF_SYNC
  } else {
    uint8_t base = rebooted ? 0 : s.status.silencePresses;
    if (d.silencePresses != base) s.evPress = true;
  }
  if (rebooted) { s.evReboot = true; dropPulse(s); }
  s.status = d;
  s.lastOkMs = now;
  s.misses = 0;
  s.okCount++;
  if (s.pulsePending && (int16_t)(d.appliedRev - s.pulseRev) >= 0) s.pulsePending = false;
  pending_ = NO_ADDR;
  retried_ = false;
  return true;
}

void Master::onTimeout(uint32_t now) {
  if (pending_ == NO_ADDR) return;
  StationLink& s = st[pending_];
  s.failCount++;
  if (s.misses < 255) s.misses++;
  if (s.online && s.misses >= OFFLINE_AFTER_MISSES && now - s.lastOkMs >= OFFLINE_AFTER_MS) {
    s.online = false;
    s.evOffline = true;
    dropPulse(s);
  }
  // one immediate retry for an online station rides out a noise burst
  if (s.online && !retried_) { retried_ = true; return; }
  retried_ = false;
  pending_ = NO_ADDR;
}

void Master::setFlag(uint8_t a, uint8_t bit, bool on) {
  if (!usable(a)) return;
  uint8_t v = on ? (st[a].want.flags | bit) : (st[a].want.flags & ~bit);
  if (v != st[a].want.flags) { st[a].want.flags = v; st[a].want.rev++; }
}

bool Master::pulse(uint8_t a, uint8_t PollData::*counter) {
  if (!usable(a) || !st[a].online) return false;
  (st[a].want.*counter)++;
  st[a].want.rev++;
  st[a].pulsePending = true;
  st[a].pulseRev = st[a].want.rev;
  return true;
}

void Master::dropPulse(StationLink& s) {
  if (s.pulsePending) { s.pulsePending = false; s.evPulseLost = true; }
}

uint8_t Master::pickNext() {
  if (next_ != NO_ADDR) { uint8_t a = next_; next_ = NO_ADDR; return a; }
  for (int pass = 0; pass < 2; pass++) {
    while (cursor_ < MAX_STATIONS) {
      uint8_t a = cursor_++;
      if (st[a].installed && st[a].online) return a;
    }
    cursor_ = 0;
    for (uint8_t i = 0; i < MAX_STATIONS; i++) {
      uint8_t a = (probe_ + i) % MAX_STATIONS;
      if (st[a].installed && !st[a].online) { probe_ = a + 1; return a; }
    }
  }
  return NO_ADDR;
}

}  // namespace firebus
