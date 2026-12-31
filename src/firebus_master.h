// FireBus controller side: poll scheduler, per-station link state, desired state.
// Not thread safe by itself: the caller locks around every call.
#pragma once
#include "firebus_protocol.h"

namespace firebus {

static const uint8_t  OFFLINE_AFTER_MISSES = 4;    // both conditions must be met
static const uint32_t OFFLINE_AFTER_MS     = 1000;

struct StationLink {
  bool       installed = false;
  bool       online    = false;
  PollData   want;                  // desired state (flags hold only HOLD/SOUNDER)
  StatusData status;                // last reported state
  uint32_t   lastOkMs  = 0;
  uint8_t    misses    = 0;
  bool       pulsePending = false;  // a one-shot command awaits confirmation
  uint16_t   pulseRev  = 0;
  // events, cleared by take()
  bool       evOnline = false, evOffline = false, evPress = false,
             evPulseLost = false, evReboot = false;
  uint32_t   okCount = 0, failCount = 0;
  bool confirmed() const { return online && status.appliedRev == want.rev; }
};

class Master {
public:
  StationLink st[MAX_STATIONS];

  void install(uint8_t a) { if (a < MAX_STATIONS) { st[a].installed = true; st[a].want.rev = 1; } }

  // ---- commands (state changes are delivered on the next cycle, and on reconnect) ----
  void setSmokeHold(uint8_t a, bool on) { setFlag(a, PF_SMOKE_HOLD, on); }
  void setSounder(uint8_t a, bool on)   { setFlag(a, PF_SOUNDER, on); }
  void setLed(uint8_t a, uint8_t mode) {
    if (usable(a) && st[a].want.led != mode) { st[a].want.led = mode; st[a].want.rev++; }
  }
  // One-shots return false if the station is offline: they are NOT replayed later.
  bool pulseSmokeReset(uint8_t a) { return pulse(a, &PollData::smokePulse); }
  bool pulseCoReset(uint8_t a)    { return pulse(a, &PollData::coPulse); }
  bool nakBlink(uint8_t a)        { return pulse(a, &PollData::nakBlink); }

  // ---- bus ----
  // Picks the next station and builds its POLL. Returns false if nothing is installed.
  bool buildPoll(uint32_t timeValid, uint32_t epoch, Frame& f);

  // Returns true if f is the reply to the outstanding poll. Anything else is ignored.
  bool onFrame(const Frame& f, uint32_t now);

  void onTimeout(uint32_t now);

  uint8_t pendingAddr() const { return pending_; }

private:
  bool usable(uint8_t a) const { return a < MAX_STATIONS && st[a].installed; }
  void setFlag(uint8_t a, uint8_t bit, bool on);
  bool pulse(uint8_t a, uint8_t PollData::*counter);
  static void dropPulse(StationLink& s);

  // All online stations once per cycle, then at most ONE offline station. An offline
  // station therefore costs one reply timeout per cycle, however many are offline.
  uint8_t pickNext();

  uint8_t pending_ = NO_ADDR, next_ = NO_ADDR, cursor_ = 0, probe_ = 0, seq_ = 0;
  bool    retried_ = false;
};

}  // namespace firebus
