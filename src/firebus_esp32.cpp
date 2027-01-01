#ifdef ARDUINO
#include <driver/uart.h>
#include "firebus_esp32.h"

namespace firebus {

bool Port::begin(HardwareSerial& s, int rxPin, int txPin, int dePin) {
  s_ = &s;
  s.setRxBufferSize(1024);    // firmware blocks arrive while flash is being written
  s.begin(BAUD, SERIAL_8N1, rxPin, txPin);
  bool ok = s.setPins(rxPin, txPin, -1, dePin);
  ok = s.setMode(UART_MODE_RS485_HALF_DUPLEX) && ok;
  s.setRxTimeout(1);        // hand bytes over after 1 idle character
  return ok;
}

void Port::send(const Frame& f) {
  uint8_t wire[MAX_WIRE];
  size_t n = encodeFrame(f, wire);
  delayMicroseconds(TURNAROUND_US);
  s_->write(wire, n);
  s_->flush();
}

bool Port::poll(Frame& f) {
  while (s_->available() > 0) {
    if (decoder.feed((uint8_t)s_->read(), f)) return true;
  }
  return false;
}

void Port::discardInput() {
  while (s_->available() > 0) s_->read();
  decoder.reset();
}

}  // namespace firebus
#endif
