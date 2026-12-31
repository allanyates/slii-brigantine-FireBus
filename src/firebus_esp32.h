// ESP32 RS-485 transport. The UART hardware drives DE (via RTS), releasing the bus
// right after the last stop bit.
#pragma once
#include <Arduino.h>
#include "firebus_protocol.h"

namespace firebus {

class Port {
public:
  Decoder decoder;

  bool begin(HardwareSerial& s, int rxPin, int txPin, int dePin);
  void send(const Frame& f);
  bool poll(Frame& f);       // drains received bytes; true when a good frame is available
  void discardInput();

private:
  HardwareSerial* s_ = nullptr;
};

}  // namespace firebus
