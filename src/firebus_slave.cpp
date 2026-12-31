#include "firebus_slave.h"

namespace firebus {

bool Slave::onFrame(const Frame& f, uint32_t now, Frame& reply) {
  PollData p;
  if (addr_ == NO_ADDR || f.dst != addr_ || f.src != MASTER_ADDR || !unpackPoll(f, p)) return false;

  bool adopt = !out_.linked || (p.flags & PF_SYNC);
  if (adopt) { lastSmokePulse_ = p.smokePulse; lastCoPulse_ = p.coPulse; lastNak_ = p.nakBlink; }
  out_.linked = true;
  out_.synced = !(p.flags & PF_SYNC);
  lastPollMs_ = now;

  smoke_.request(p.flags & PF_SMOKE_HOLD, now);
  sounder_.request(p.flags & PF_SOUNDER, now);
  if (p.led != ledReq_) { ledReq_ = p.led; led_.request(false, now); }
  led_.request(p.led != LED_OFF, now);

  if (p.smokePulse != lastSmokePulse_) { lastSmokePulse_ = p.smokePulse; smokePulse_.start(now); }
  if (p.coPulse != lastCoPulse_)       { lastCoPulse_ = p.coPulse;       coPulse_.start(now); }
  if (p.nakBlink != lastNak_)          { lastNak_ = p.nakBlink;          out_.nakCount++; }

  if (p.flags & PF_TIME_VALID) { timeValid = true; epoch = p.epoch; }

  status.appliedRev = p.rev;
  tick(now);                                   // outputs are live before we confirm them

  reply.dst = MASTER_ADDR; reply.src = addr_; reply.type = FRAME_STATUS;
  reply.seq = f.seq; reply.len = STATUS_LEN;
  packStatus(status, reply.payload);
  return true;
}

const Outputs& Slave::tick(uint32_t now) {
  if (out_.linked && now - lastPollMs_ >= LINK_TIMEOUT_MS) {
    out_.linked = out_.synced = false;
    smoke_.request(false, now);                // fail safe: detector powered,
    sounder_.request(false, now);              // sounder off,
    led_.request(false, now);                  // LED off
    ledReq_ = LED_OFF;
  }
  bool caps_smoke = status.caps & CAP_SMOKE;
  bool hold  = smoke_.active(now, SMOKE_HOLD_MAX_MS);
  bool pulse = smokePulse_.active(now, SMOKE_PULSE_MS);
  out_.smokeRelay = caps_smoke && (hold || pulse);
  out_.sounder    = caps_smoke && sounder_.active(now, SOUNDER_MAX_MS);
  out_.coRelay    = (status.caps & CAP_CO) && coPulse_.active(now, CO_PULSE_MS);
  out_.led        = led_.active(now, LED_MAX_MS) ? ledReq_ : (uint8_t)LED_OFF;

  status.outputs = (out_.smokeRelay ? OUT_SMOKE_OFF : 0) | (out_.sounder ? OUT_SOUNDER : 0) |
                   (out_.coRelay ? OUT_CO_RESET : 0) |
                   ((smoke_.tripped || sounder_.tripped) ? OUT_FAILSAFE_TRIPPED : 0);
  return out_;
}

}  // namespace firebus
