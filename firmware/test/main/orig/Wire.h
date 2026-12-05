// Fake Wire on the rig's I2C buses.
#pragma once
#include "Arduino.h"

class TwoWire {
public:
  const int bus;
  uint8_t address = 0;
  std::vector<uint8_t> tx, rx;
  size_t at = 0;
  explicit TwoWire(int n) : bus(n) {}
  void begin() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t a) { address = a; tx.clear(); }
  size_t write(uint8_t b) { tx.push_back(b); return 1; }
  size_t write(const uint8_t *p, size_t n) { tx.insert(tx.end(), p, p + n); return n; }
  uint8_t endTransmission(uint8_t stop = 1) { return uint8_t(rig_i2c_write(bus, address, tx.data(), int(tx.size()), stop)); }
  uint8_t requestFrom(uint8_t a, uint8_t n) {
    rx.assign(n, 0);
    at = 0;
    const int got = rig_i2c_read(bus, a, rx.data(), n);
    rx.resize(got);
    return uint8_t(got);
  }
  int available() { return int(rx.size() - at); }
  int read() { return at < rx.size() ? rx[at++] : -1; }
};
extern TwoWire Wire, Wire2;
