#ifdef ARDUINO
#include "firebus_fw.h"
#include <MD5Builder.h>
#include <esp_ota_ops.h>

namespace firebus {

// ---- Storage ------------------------------------------------------------------------------------

bool FwStore::open(uint32_t bytes, const uint8_t sum[16]) {
  esp_ota_img_states_t state;
  // Never overwrite the fall back image while this one is still on trial
  if ((esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK) &&
      (state == ESP_OTA_IMG_PENDING_VERIFY)) {
    return false;
  }
  part_   = esp_ota_get_next_update_partition(NULL);
  erased_ = 0;
  size    = bytes;
  memcpy(md5, sum, 16);
  return part_ && bytes && (bytes <= part_->size);
}

bool FwStore::eraseTo(uint32_t end) {
  while (erased_ < end) {
    if (esp_partition_erase_range(part_, erased_, 4096) != ESP_OK) return false;
    erased_ += 4096;
    vTaskDelay(pdMS_TO_TICKS(10));          // Let polls through between sectors
  }
  return true;
}

bool FwStore::write(uint32_t offset, const uint8_t *data, size_t n) {
  return (offset + n <= size) && (offset + n <= erased_) &&
         (esp_partition_write(part_, offset, data, n) == ESP_OK);
}

bool FwStore::read(uint32_t offset, uint8_t *data, size_t n) const {
  return part_ && (esp_partition_read(part_, offset, data, n) == ESP_OK);
}

bool FwStore::verify() const {
  uint8_t    buffer[512], sum[16];
  MD5Builder builder;
  builder.begin();
  for (uint32_t offset = 0; offset < size; offset += sizeof(buffer)) {
    size_t n = min((uint32_t)sizeof(buffer), size - offset);
    if (!read(offset, buffer, n)) return false;
    builder.add(buffer, n);
  }
  builder.calculate();
  builder.getBytes(sum);
  return !memcmp(sum, md5, 16);
}

bool FwStore::activate() const {
  return part_ && (esp_ota_set_boot_partition(part_) == ESP_OK);
}

// ---- Station ------------------------------------------------------------------------------------

bool FwStation::begin(uint8_t addr, const char *runningMd5, bool (*mayRestart)()) {
  addr_       = addr < MAX_STATIONS ? addr : NO_ADDR;
  mayRestart_ = mayRestart;
  for (uint8_t i = 0; i < 16; i++) {
    unsigned value = 0;
    sscanf(runningMd5 + 2 * i, "%2x", &value);
    running_[i] = value;
  }
  return xTaskCreatePinnedToCore(worker, "fwStation", 4096, this, 1, &task_, 1) == pdPASS;
}

// Slow flash work, kept away from the bus task
void FwStation::worker(void *self) {
  FwStation &s = *static_cast<FwStation *>(self);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (s.state_ == FW_ERASING) {
      s.state_ = s.store_.eraseTo(s.store_.size) ? FW_RECEIVING : FW_FAILED;
    }
    else if (s.state_ == FW_VERIFYING) {
      s.state_ = s.store_.verify() ? FW_READY : FW_FAILED;
    }
    else if (s.state_ == FW_ACTIVATING) {
      vTaskDelay(pdMS_TO_TICKS(300));       // Let the reply leave
      if (s.store_.activate()) esp_restart();
      s.state_ = FW_FAILED;
    }
  }
}

void FwStation::fill(const Frame &f, Frame &reply, uint8_t state) const {
  reply.dst = MASTER_ADDR; reply.src = addr_; reply.type = FRAME_FW_STATE; reply.seq = f.seq;
  reply.len = 21;
  reply.payload[0] = state;
  put32(reply.payload + 1, next_);
  memcpy(reply.payload + 5, running_, 16);
}

bool FwStation::onFrame(const Frame &f, Frame &reply) {

  if (!task_ || (addr_ == NO_ADDR) || (f.src != MASTER_ADDR) ||
      ((f.dst != addr_) && (f.dst != BROADCAST_ADDR))) {
    return false;
  }

  bool busy = (state_ == FW_ERASING) || (state_ == FW_VERIFYING) || (state_ == FW_ACTIVATING);

  if ((f.type == FRAME_FW_BEGIN) && (f.len == 20) && !busy) {
    bool same = !memcmp(store_.md5, f.payload + 4, 16) && (state_ != FW_IDLE) && (state_ != FW_FAILED);
    if (!same) {
      next_  = 0;
      state_ = store_.open(get32(f.payload), f.payload + 4) ? FW_ERASING : FW_FAILED;
      xTaskNotifyGive(task_);
    }
  }
  else if ((f.type == FRAME_FW_DATA) && (f.len > 4) && (state_ == FW_RECEIVING) &&
           (get32(f.payload) == next_)) {            // Gaps are resent by the controller
    size_t n = f.len - 4;
    if (!store_.write(next_, f.payload + 4, n)) {
      state_ = FW_FAILED;
    }
    else {
      next_ = next_ + n;
      if (next_ >= store_.size) {
        state_ = FW_VERIFYING;
        xTaskNotifyGive(task_);
      }
    }
  }
  else if ((f.type == FRAME_FW_QUERY) && (f.dst == addr_)) {
    fill(f, reply, state_);
    return true;
  }
  else if ((f.type == FRAME_FW_ACTIVATE) && (f.dst == addr_) && (f.len == 16)) {
    if ((state_ == FW_READY) && !memcmp(store_.md5, f.payload, 16)) {
      if (mayRestart_ && !mayRestart_()) {
        fill(f, reply, FW_REFUSED);
        return true;
      }
      state_ = FW_ACTIVATING;
      xTaskNotifyGive(task_);
    }
    fill(f, reply, state_);
    return true;
  }
  return false;

}

// ---- Controller ---------------------------------------------------------------------------------

void FwDistributor::enter(Phase p) {
  phase_ = p; at_ = 0; since_ = last_ = millis(); querying_ = false; blocks_ = 0;
  memset(misses_, 0, sizeof(misses_));
}

bool FwDistributor::start(uint16_t installed) {
  if (busy()) return false;
  for (uint8_t a = 0; a < STATION_COUNT; a++) {
    result_[a] = (installed & (1 << a)) ? PENDING : NONE;
  }
  ending_ = "";
  enter(CHECK);
  return true;
}

void FwDistributor::finish(const char *why) {
  for (uint8_t a = 0; a < STATION_COUNT; a++) {
    if (result_[a] == TARGET) result_[a] = SKIPPED;
  }
  ending_ = why;
  phase_  = IDLE;
}

bool FwDistributor::targets() const {
  for (uint8_t a = 0; a < STATION_COUNT; a++) {
    if (result_[a] == TARGET) return true;
  }
  return false;
}

bool FwDistributor::query(Port &port, uint8_t a, uint8_t type, uint8_t &state, uint32_t &next, uint8_t sum[16]) {
  Frame tx, rx;
  tx.dst = a; tx.src = MASTER_ADDR; tx.type = type; tx.seq = ++seq_;
  tx.len = (type == FRAME_FW_ACTIVATE) ? 16 : 0;
  if (tx.len) memcpy(tx.payload, store.md5, 16);
  port.discardInput();
  port.send(tx);
  uint32_t start = millis();
  while ((millis() - start) < 30) {
    while (port.poll(rx)) {
      if ((rx.type == FRAME_FW_STATE) && (rx.src == a) && (rx.seq == seq_) && (rx.len == 21)) {
        state = rx.payload[0];
        next  = get32(rx.payload + 1);
        memcpy(sum, rx.payload + 5, 16);
        version_[a] = ((uint32_t)sum[0] << 24) | ((uint32_t)sum[1] << 16) | ((uint32_t)sum[2] << 8) | sum[3];
        silent_[a]  = 0;
        return true;
      }
    }
    vTaskDelay(1);
  }
  return false;
}

// One station every two seconds, so the versions are on hand when asked for
void FwDistributor::survey(Port &port) {
  if ((millis() - surveyed_) < 2000) return;
  surveyed_ = millis();
  for (uint8_t i = 0; i < STATION_COUNT; i++) {
    surveyAt_ = (surveyAt_ + 1) % STATION_COUNT;
    if (installed_ & (1 << surveyAt_)) {
      uint8_t  state, sum[16];
      uint32_t next;
      if (!query(port, surveyAt_, FRAME_FW_QUERY, state, next, sum) && (++silent_[surveyAt_] >= 3)) {
        version_[surveyAt_] = 0;
        silent_[surveyAt_]  = 3;
      }
      return;
    }
  }
}

void FwDistributor::step(Port &port, bool alarm, uint16_t installed) {

  installed_ = installed;
  if (phase_ == IDLE) {
    if (!alarm) survey(port);
    return;
  }
  if (alarm) { finish("Stopped: alarm active"); return; }

  uint8_t  state, sum[16];
  uint32_t next;
  Frame    f;
  f.dst = BROADCAST_ADDR; f.src = MASTER_ADDR;

  if (phase_ == CHECK) {
    while ((at_ < STATION_COUNT) && (result_[at_] != PENDING)) at_++;
    if (at_ >= STATION_COUNT) {
      if (!targets()) { finish("Done: nothing to update"); return; }
      enter(ERASE);
      return;
    }
    if (query(port, at_, FRAME_FW_QUERY, state, next, sum)) {
      result_[at_] = memcmp(sum, store.md5, 16) ? TARGET : CURRENT;
    }
    else if (++misses_[at_] >= 5) {
      result_[at_] = NO_REPLY;
    }
  }

  else if (phase_ == ERASE) {
    if (blocks_ < 3) {                       // Repeated: a broadcast is not acknowledged
      f.type = FRAME_FW_BEGIN; f.len = 20;
      put32(f.payload, store.size);
      memcpy(f.payload + 4, store.md5, 16);
      port.send(f);
      blocks_++;
      return;
    }
    if ((millis() - last_) < 200) return;
    last_ = millis();
    bool waiting = false;
    for (uint8_t a = 0; a < STATION_COUNT; a++) {
      waiting |= (result_[a] == TARGET) && (misses_[a] != 255);
    }
    if (!waiting || ((millis() - since_) > 90000)) {
      for (uint8_t a = 0; a < STATION_COUNT; a++) {
        if ((result_[a] == TARGET) && (misses_[a] != 255)) result_[a] = FAILED;
      }
      if (!targets()) { finish("Failed: no station ready"); return; }
      pos_ = 0; low_ = store.size;
      enter(SEND);
      return;
    }
    do { at_ = (at_ + 1) % STATION_COUNT; } while ((result_[at_] != TARGET) || (misses_[at_] == 255));
    if (query(port, at_, FRAME_FW_QUERY, state, next, sum)) {
      if (state == FW_RECEIVING || state == FW_READY) misses_[at_] = 255;   // 255: erased
      else if (state == FW_FAILED) result_[at_] = FAILED;
    }
  }

  else if (phase_ == SEND) {
    if (!querying_) {
      size_t n = min((uint32_t)FW_BLOCK, store.size - pos_);
      f.type = FRAME_FW_DATA; f.len = 4 + n;
      put32(f.payload, pos_);
      if (!store.read(pos_, f.payload + 4, n)) { finish("Failed: flash read"); return; }
      port.send(f);
      pos_ += n;
      if ((++blocks_ >= 64) || (pos_ >= store.size)) {
        querying_ = true; at_ = 0; blocks_ = 0; low_ = store.size;
      }
      return;
    }
    while ((at_ < STATION_COUNT) && (result_[at_] != TARGET)) at_++;
    if (at_ >= STATION_COUNT) {              // Everyone asked: go back to the furthest behind
      querying_ = false;
      if (!targets()) { finish("Failed: all stations dropped out"); return; }
      if (low_ >= store.size) { enter(VERIFY); return; }
      pos_ = low_;
      return;
    }
    if (query(port, at_, FRAME_FW_QUERY, state, next, sum)) {
      misses_[at_] = 0;
      if ((state != FW_RECEIVING) && (state != FW_VERIFYING) && (state != FW_READY)) result_[at_] = FAILED;
      else low_ = min(low_, next);
      at_++;
    }
    else if (++misses_[at_] >= 8) {
      result_[at_] = NO_REPLY;
    }
  }

  else if (phase_ == VERIFY) {
    if ((millis() - last_) < 200) return;
    last_ = millis();
    bool waiting = false;
    for (uint8_t a = 0; a < STATION_COUNT; a++) {
      waiting |= (result_[a] == TARGET) && (misses_[a] != 255);
    }
    if (!waiting || ((millis() - since_) > 30000)) {
      for (uint8_t a = 0; a < STATION_COUNT; a++) {
        if ((result_[a] == TARGET) && (misses_[a] != 255)) result_[a] = FAILED;
      }
      if (!targets()) { finish("Failed: verification"); return; }
      enter(ACTIVATE);
      return;
    }
    do { at_ = (at_ + 1) % STATION_COUNT; } while ((result_[at_] != TARGET) || (misses_[at_] == 255));
    if (query(port, at_, FRAME_FW_QUERY, state, next, sum)) {
      if (state == FW_READY) misses_[at_] = 255;
      else if (state == FW_FAILED) result_[at_] = FAILED;
    }
  }

  else if (phase_ == ACTIVATE) {             // One station at a time
    while ((at_ < STATION_COUNT) && (result_[at_] != TARGET)) at_++;
    if (at_ >= STATION_COUNT) { finish("Done"); return; }
    if ((millis() - last_) < 200) return;
    last_ = millis();
    if (query(port, at_, FRAME_FW_ACTIVATE, state, next, sum)) {
      if (state == FW_REFUSED)      { result_[at_] = REFUSED; finish("Stopped: station in use"); }
      else if (state == FW_ACTIVATING) { phase_ = RETURN; since_ = last_ = millis(); }
      else                          { result_[at_] = FAILED; finish("Stopped: could not activate"); }
    }
    else if (++misses_[at_] >= 10) {
      phase_ = RETURN; since_ = last_ = millis();      // The reply may have been lost
    }
  }

  else if (phase_ == RETURN) {
    if (((millis() - since_) < 6000) || ((millis() - last_) < 500)) return;
    last_ = millis();
    if (query(port, at_, FRAME_FW_QUERY, state, next, sum)) {
      if (!memcmp(sum, store.md5, 16))  { result_[at_] = UPDATED; phase_ = ACTIVATE; at_++; }
      else                              { result_[at_] = OLD_AGAIN; finish("Stopped: rolled back"); }
    }
    else if ((millis() - since_) > 60000) {
      result_[at_] = NOT_BACK;
      finish("Stopped: station not back");
    }
  }

}

void FwDistributor::status(char *text, size_t size) const {
  unsigned percent = (phase_ == SEND) ? (unsigned)((uint64_t)pos_ * 100 / store.size) : 0;
  size_t   used    = snprintf(text, size, "%u,%u,%s", (unsigned)phase_, percent, busy() ? "" : ending_);
  for (uint8_t a = 0; (a < STATION_COUNT) && (used < size); a++) {
    if (!(installed_ & (1 << a))) continue;
    if (version_[a]) {
      used += snprintf(text + used, size - used, ";%u,%u,%08lx", a, result_[a], (unsigned long)version_[a]);
    }
    else {
      used += snprintf(text + used, size - used, ";%u,%u,-", a, result_[a]);
    }
  }
}

}  // namespace firebus
#endif
