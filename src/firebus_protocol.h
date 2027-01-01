// FireBus - wire protocol shared by the controller and the stations.
// No Arduino dependencies, so it can be unit tested on a PC.
//
// Wire:   00 | COBS( ver dst src type seq len payload[len] crc16 ) | 00
// Model:  the controller is the only initiator. One POLL -> one STATUS.
//         POLL carries the COMPLETE desired state, STATUS the COMPLETE actual state,
//         so a lost frame costs one cycle and nothing ever has to be replayed.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace firebus {

static const uint8_t  VERSION       = 1;
static const uint8_t  MASTER_ADDR   = 0xF0;
static const uint8_t  NO_ADDR       = 0xFF;
static const uint8_t  MAX_STATIONS  = 9;
static const size_t   MAX_PAYLOAD   = 200;                   // raw frame stays under 254 for COBS
static const size_t   MAX_RAW       = 6 + MAX_PAYLOAD + 2;
static const size_t   MAX_WIRE      = MAX_RAW + 1 + 2;       // COBS overhead + 2 delimiters

static const uint32_t BAUD             = 115200;
static const uint32_t REPLY_TIMEOUT_MS = 20;    // a full exchange is normally about 5 ms
static const uint32_t TURNAROUND_US    = 300;   // bus settle time before either end transmits
static const uint32_t LINK_TIMEOUT_MS  = 3000;  // station: no poll for this long -> safe state

enum FrameType : uint8_t { FRAME_POLL = 1, FRAME_STATUS = 2,
                           FRAME_FW_BEGIN = 3, FRAME_FW_DATA = 4, FRAME_FW_QUERY = 5,
                           FRAME_FW_STATE = 6, FRAME_FW_ACTIVATE = 7 };   // firmware update
static const uint8_t BROADCAST_ADDR = 0xFE;   // no reply
enum LedMode   : uint8_t { LED_OFF = 0, LED_ON = 1, LED_BLINK = 2 };

// POLL flags
static const uint8_t PF_SYNC       = 0x01;  // you are not yet online: adopt counters, do not act on them
static const uint8_t PF_SMOKE_HOLD = 0x02;  // keep the smoke detector unpowered (silence / verify)
static const uint8_t PF_SOUNDER    = 0x04;  // reverse smoke detector power (sounder on)
static const uint8_t PF_TIME_VALID = 0x08;

// STATUS capability bits
static const uint8_t CAP_LARGE = 0x01, CAP_SMOKE = 0x02, CAP_CO = 0x04, CAP_HEAT = 0x08, CAP_ENV = 0x10;
// STATUS sensor bits
static const uint8_t SN_SMOKE_ALARM = 0x01, SN_SMOKE_FAULT = 0x02, SN_CO_ALARM = 0x04,
                     SN_CO_FAULT = 0x08, SN_HEAT_ALARM = 0x10, SN_ENV_VALID = 0x20;
// STATUS output bits (what the relays are really doing)
static const uint8_t OUT_SMOKE_OFF = 0x01, OUT_SOUNDER = 0x02, OUT_CO_RESET = 0x04,
                     OUT_FAILSAFE_TRIPPED = 0x80;

struct PollData {
  uint8_t  flags       = 0;
  uint8_t  led         = LED_OFF;
  uint8_t  smokePulse  = 0;   // counters: a change means "do it once"
  uint8_t  coPulse     = 0;
  uint8_t  nakBlink    = 0;   // "silence refused" double blink
  uint16_t rev         = 0;   // revision of this desired state
  uint32_t epoch       = 0;   // GMT seconds, valid if PF_TIME_VALID
};
static const size_t POLL_LEN = 11;

struct StatusData {
  uint8_t  caps          = 0;
  uint8_t  sensors       = 0;
  uint8_t  outputs       = 0;
  uint8_t  silencePresses = 0;  // counter, so a lost reply cannot lose a button press
  uint16_t appliedRev    = 0;   // positive confirmation of the desired state
  uint16_t bootId        = 0;   // random per boot, so the controller sees reboots
  int16_t  tempC10       = 0;
  uint16_t humidity10    = 0;
};
static const size_t STATUS_LEN = 12;

struct Frame {
  uint8_t dst = 0, src = 0, type = 0, seq = 0, len = 0;
  uint8_t payload[MAX_PAYLOAD];
};

inline void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
inline void put32(uint8_t* p, uint32_t v) { put16(p, v & 0xFFFF); put16(p + 2, v >> 16); }
inline uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t get32(const uint8_t* p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

void packPoll(const PollData& d, uint8_t* p);
bool unpackPoll(const Frame& f, PollData& d);
void packStatus(const StatusData& d, uint8_t* p);
bool unpackStatus(const Frame& f, StatusData& d);

// CRC-16/CCITT-FALSE: detects all 1, 2 and 3 bit errors at these frame sizes.
uint16_t crc16(const uint8_t* p, size_t n);

// Encodes a frame into out[MAX_WIRE]; returns the number of bytes to transmit (0 = too long).
size_t encodeFrame(const Frame& f, uint8_t* out);

// Byte-at-a-time, non-blocking. Resynchronises on the next 0x00 after any damage.
class Decoder {
public:
  bool feed(uint8_t b, Frame& f);
  void reset() { n_ = 0; overflow_ = false; }
  uint32_t errors = 0;

private:
  bool decode(Frame& f);
  uint8_t buf_[MAX_RAW + 1];
  size_t  n_ = 0;
  bool    overflow_ = false;
};

}  // namespace firebus
