// FireBus station side: answers polls and runs the outputs with fail-safes.
// Hardware independent. Single threaded: call everything from the bus task.
#pragma once
#include "firebus_protocol.h"

namespace firebus {

static const uint32_t SMOKE_HOLD_MAX_MS = 45UL * 60UL * 1000UL;
static const uint32_t SOUNDER_MAX_MS    = 5UL * 60UL * 1000UL;
static const uint32_t LED_MAX_MS        = 45UL * 60UL * 1000UL;
static const uint32_t SMOKE_PULSE_MS    = 1000;
static const uint32_t CO_PULSE_MS       = 1000;

// A level output that trips off after maxMs. Repeating the same request does NOT
// restart the clock; the request has to drop before it can be honoured again.
struct LimitedOutput {
  bool     want = false, tripped = false;
  uint32_t since = 0;
  void request(bool on, uint32_t now) {
    if (on && !want) { since = now; tripped = false; }
    if (!on) tripped = false;
    want = on;
  }
  bool active(uint32_t now, uint32_t maxMs) {
    if (want && !tripped && now - since >= maxMs) tripped = true;
    return want && !tripped;
  }
};

struct PulseOutput {
  bool     running = false;
  uint32_t since = 0;
  void start(uint32_t now) { running = true; since = now; }
  bool active(uint32_t now, uint32_t durMs) {
    if (running && now - since >= durMs) running = false;
    return running;
  }
};

struct Outputs {
  bool    smokeRelay = false;   // true = detector unpowered
  bool    sounder    = false;
  bool    coRelay    = false;
  uint8_t led        = LED_OFF;
  uint8_t nakCount   = 0;       // changes when a double blink is requested
  bool    linked     = false;   // polls arriving
  bool    synced     = false;   // and the controller has us online (both directions work)
};

class Slave {
public:
  StatusData status;            // application fills caps, sensors, temp, humidity, bootId
  bool       timeValid = false;
  uint32_t   epoch = 0;

  void begin(uint8_t addr, uint16_t bootId) {
    addr_ = addr < MAX_STATIONS ? addr : NO_ADDR;   // invalid switch setting: stay silent
    status.bootId = bootId;
  }

  void silencePressed() { if (out_.linked) status.silencePresses++; }

  // Returns true if reply must be transmitted.
  bool onFrame(const Frame& f, uint32_t now, Frame& reply);

  // Call at least every few milliseconds.
  const Outputs& tick(uint32_t now);

private:
  uint8_t       addr_ = NO_ADDR, ledReq_ = LED_OFF, lastSmokePulse_ = 0, lastCoPulse_ = 0, lastNak_ = 0;
  uint32_t      lastPollMs_ = 0;
  LimitedOutput smoke_, sounder_, led_;
  PulseOutput   smokePulse_, coPulse_;
  Outputs       out_;
};

}  // namespace firebus
