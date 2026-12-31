// Wrap-safe one-shot deadlines on a 32-bit millisecond clock. 0 means "not set".
// Intervals must be under 24 days, and pending() must be called at least that often.
#pragma once
#include <stdint.h>

inline uint32_t deadlineAfter(uint32_t now, uint32_t ms) {
  uint32_t d = now + ms;
  return d ? d : 1;
}

inline bool deadlinePending(uint32_t &d, uint32_t now) {
  if (d && (int32_t)(now - d) >= 0) d = 0;   // expired: forget it, so it can never come back
  return d != 0;
}
