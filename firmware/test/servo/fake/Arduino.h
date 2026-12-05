// lib/SCServo's view of the Teensy, simulated (wire.c): millis() and Serial4.
#pragma once
#include <stddef.h>
#include <stdint.h>

extern "C" {
uint64_t wire_now(void);       // CPU cycles
int wire_read(void);           // a received byte, or -1
void wire_write(uint8_t b);    // sent
void wire_flush(void);         // the transmission is over (TXDIR released)
}
inline unsigned long millis() { return wire_now() / 151200; }
class HardwareSerial {
public:
  int read() { return wire_read(); }
  size_t write(const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; ++i) wire_write(p[i]);
    return n;
  }
  void flush() { wire_flush(); }
};
