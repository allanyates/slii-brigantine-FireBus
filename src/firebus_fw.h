// Fire station firmware updates over the bus.
// The controller stages the image in its spare application slot, broadcasts it to all
// stations between normal polls, then restarts the stations one at a time.
#pragma once
#include <Arduino.h>
#include <esp_partition.h>
#include "firebus_esp32.h"
#include "fire_stations.h"

namespace firebus {

static const size_t FW_BLOCK = 192;

enum FwState : uint8_t { FW_IDLE, FW_ERASING, FW_RECEIVING, FW_VERIFYING, FW_READY,
                         FW_ACTIVATING, FW_FAILED, FW_REFUSED };

// An image held in the spare application slot
class FwStore {
public:
  bool open(uint32_t size, const uint8_t md5[16]);
  bool eraseTo(uint32_t end);                               // One sector at a time
  bool write(uint32_t offset, const uint8_t *data, size_t n);
  bool read(uint32_t offset, uint8_t *data, size_t n) const;
  bool verify() const;                                      // MD5 of what is in flash
  bool activate() const;                                    // Boot it next time
  uint32_t size = 0;
  uint8_t  md5[16] = {};
private:
  const esp_partition_t *part_ = nullptr;
  uint32_t erased_ = 0;
};

// Station side
class FwStation {
public:
  // runningMd5 is 32 hex characters. mayRestart is false while the station is in use
  bool begin(uint8_t addr, const char *runningMd5, bool (*mayRestart)());
  bool onFrame(const Frame &f, Frame &reply);               // Bus task. true: send reply
private:
  static void worker(void *self);
  void fill(const Frame &f, Frame &reply, uint8_t state) const;
  FwStore          store_;
  uint8_t          addr_ = NO_ADDR, running_[16] = {};
  bool           (*mayRestart_)() = nullptr;
  volatile uint8_t state_ = FW_IDLE;
  volatile uint32_t next_ = 0;
  TaskHandle_t     task_ = nullptr;
};

// Controller side. step() is called by the bus task between polls
class FwDistributor {
public:
  FwStore store;                                            // Filled over Wi-Fi
  bool start(uint16_t installed);                           // Store is complete and verified
  void step(Port &port, bool alarm, uint16_t installed);
  bool busy() const { return phase_ != IDLE; }
  // "phase,percent,ending;station,result,version;..." version is 8 hex digits, or -
  void status(char *text, size_t size) const;
private:
  enum Phase  : uint8_t { IDLE, CHECK, ERASE, SEND, VERIFY, ACTIVATE, RETURN };
  enum Result : uint8_t { NONE, PENDING, CURRENT, TARGET, UPDATED, NO_REPLY, FAILED, REFUSED, NOT_BACK, OLD_AGAIN, SKIPPED };
  bool query(Port &port, uint8_t a, uint8_t type, uint8_t &state, uint32_t &next, uint8_t md5[16]);
  void enter(Phase p);
  void finish(const char *why);
  bool targets() const;
  Phase            phase_  = IDLE;
  volatile uint8_t result_[STATION_COUNT] = {};
  uint8_t          misses_[STATION_COUNT] = {};
  const char      *ending_ = "";
  uint32_t         pos_ = 0, low_ = 0, since_ = 0, last_ = 0;
  uint16_t         blocks_ = 0;
  uint8_t          at_ = 0, seq_ = 0;
  void survey(Port &port);                                  // Versions, while idle
  uint32_t         version_[STATION_COUNT] = {};            // First 4 bytes of the MD5, 0 unknown
  uint32_t         surveyed_ = 0;
  uint16_t         installed_ = 0;
  uint8_t          surveyAt_ = 0, silent_[STATION_COUNT] = {};
  bool             querying_ = false;
};

}  // namespace firebus
