#include "firebus_protocol.h"

namespace firebus {

void packPoll(const PollData& d, uint8_t* p) {
  p[0] = d.flags; p[1] = d.led; p[2] = d.smokePulse; p[3] = d.coPulse; p[4] = d.nakBlink;
  put16(p + 5, d.rev); put32(p + 7, d.epoch);
}

bool unpackPoll(const Frame& f, PollData& d) {
  if (f.type != FRAME_POLL || f.len != POLL_LEN) return false;
  const uint8_t* p = f.payload;
  d.flags = p[0]; d.led = p[1]; d.smokePulse = p[2]; d.coPulse = p[3]; d.nakBlink = p[4];
  d.rev = get16(p + 5); d.epoch = get32(p + 7);
  return d.led <= LED_BLINK;
}

void packStatus(const StatusData& d, uint8_t* p) {
  p[0] = d.caps; p[1] = d.sensors; p[2] = d.outputs; p[3] = d.silencePresses;
  put16(p + 4, d.appliedRev); put16(p + 6, d.bootId);
  put16(p + 8, (uint16_t)d.tempC10); put16(p + 10, d.humidity10);
}

bool unpackStatus(const Frame& f, StatusData& d) {
  if (f.type != FRAME_STATUS || f.len != STATUS_LEN) return false;
  const uint8_t* p = f.payload;
  d.caps = p[0]; d.sensors = p[1]; d.outputs = p[2]; d.silencePresses = p[3];
  d.appliedRev = get16(p + 4); d.bootId = get16(p + 6);
  d.tempC10 = (int16_t)get16(p + 8); d.humidity10 = get16(p + 10);
  return true;
}

uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

size_t encodeFrame(const Frame& f, uint8_t* out) {
  if (f.len > MAX_PAYLOAD) return 0;
  uint8_t raw[MAX_RAW];
  raw[0] = VERSION; raw[1] = f.dst; raw[2] = f.src; raw[3] = f.type; raw[4] = f.seq; raw[5] = f.len;
  memcpy(raw + 6, f.payload, f.len);
  size_t n = 6 + f.len;
  put16(raw + n, crc16(raw, n));
  n += 2;

  size_t o = 0;
  out[o++] = 0x00;                       // flush any line noise at the receiver
  size_t codeAt = o++;
  uint8_t code = 1;
  for (size_t i = 0; i < n; i++) {       // COBS (n < 254, so no block splitting needed)
    if (raw[i] == 0) { out[codeAt] = code; codeAt = o++; code = 1; }
    else             { out[o++] = raw[i]; code++; }
  }
  out[codeAt] = code;
  out[o++] = 0x00;
  return o;
}

bool Decoder::feed(uint8_t b, Frame& f) {
  if (b != 0x00) {
    if (n_ < sizeof(buf_)) buf_[n_++] = b; else overflow_ = true;
    return false;
  }
  bool ok = !overflow_ && n_ > 0 && decode(f);
  if (!ok && (n_ > 0 || overflow_)) errors++;
  reset();
  return ok;
}

bool Decoder::decode(Frame& f) {
  uint8_t raw[MAX_RAW];
  size_t o = 0, i = 0;
  while (i < n_) {
    uint8_t code = buf_[i++];
    for (uint8_t k = 1; k < code; k++) {
      if (i >= n_ || o >= sizeof(raw)) return false;
      raw[o++] = buf_[i++];
    }
    if (i < n_) {
      if (o >= sizeof(raw)) return false;
      raw[o++] = 0;
    }
  }
  if (o < 8 || raw[0] != VERSION || raw[5] > MAX_PAYLOAD || o != (size_t)raw[5] + 8) return false;
  if (crc16(raw, o - 2) != get16(raw + o - 2)) return false;
  f.dst = raw[1]; f.src = raw[2]; f.type = raw[3]; f.seq = raw[4]; f.len = raw[5];
  memcpy(f.payload, raw + 6, f.len);
  return true;
}

}  // namespace firebus
