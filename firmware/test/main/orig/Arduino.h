// Fake Teensy core for running ../teensy/src/del2/main.cpp on the rig (test/main): the same time,
// control timer, servos, I2C, USB, EEPROM, ADC and audio as src/main.c gets in ../new.c.
#pragma once
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <math.h>
#include <algorithm>
#include <string>
#include <vector>

#include "rig.h"

#define PROGMEM
#define pgm_read_byte(addr) (*(const unsigned char *)(addr))
#define pgm_read_word(addr) (*(const unsigned short *)(addr))
#define pgm_read_dword(addr) (*(const unsigned long *)(addr))  // 64-bit: GFX reads pointers with it
constexpr unsigned SERIAL_8N1_HALF_DUPLEX = 0x200;
#define PI 3.1415926535897932384626433832795
using std::max;
using std::min;
inline float radians(float deg) { return deg * float(M_PI) / 180; }

constexpr uint32_t F_CPU_ACTUAL = RIG_F_CPU;
constexpr int LED_BUILTIN = 13, OUTPUT = 1;
constexpr uint8_t A0 = 14;

inline uint32_t micros() { return uint32_t(rig_us); }
inline uint32_t millis() { return uint32_t(rig_us / 1000); }
inline void delay(unsigned long ms) { rig_us += uint64_t(ms) * 1000; }
#define ARM_DWT_CYCCNT (rig_cycles())

inline uint32_t basepriGet() { return rig_basepri; }
inline void basepriSet(uint32_t v) { rig_basepri = v; }
class IntervalTimer {
public:
  bool begin(void (*f)(), uint32_t us) { rig_timer_start(f, us); return true; }
  void update(uint32_t us) { rig_timer_update(us); }
  void priority(uint8_t) {}
};

inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int v) { if (pin == LED_BUILTIN) rig_led(v); }
inline int analogRead(uint8_t pin) { return pin == A0 ? rig_adc() : 0; }
inline void analogReadResolution(int) {}

class elapsedMillis {
  uint32_t start;
public:
  elapsedMillis() : start(millis()) {}
  operator uint32_t() const { return millis() - start; }
  elapsedMillis &operator=(uint32_t v) { start = millis() - v; return *this; }
};

class __FlashStringHelper;
class String {
public:
  std::string s;
  size_t length() const { return s.size(); }
  const char *c_str() const { return s.c_str(); }
};

class Print {
public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; ++i) write(p[i]);
    return n;
  }
  size_t print(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t print(char c) { return write(uint8_t(c)); }
};

class FakeUsb {
public:
  void begin(unsigned long) {}
  int available() { return rig_usb_available(); }
  int read() { return rig_usb_read(); }
  int availableForWrite() { return rig_usb_room(); }
  size_t write(const uint8_t *p, size_t n) { rig_usb_write(p, int(n)); return n; }
  void flush() {}
  explicit operator bool() const { return rig_usb_connected(); }
};

class HardwareSerial {
public:
  virtual ~HardwareSerial() = default;
  virtual int read() = 0;
  virtual size_t write(const unsigned char *, size_t) = 0;
  virtual size_t write(unsigned char c) { return write(&c, 1); }
  virtual void flush() = 0;
};

// Serial4 with the rig's servos: a packet goes out on flush(); a missing reply costs SCServo's
// timeout (2 empty reads of 1 ms each, what readSCS() waits with IOTimeOut 1).
class RigBus : public HardwareSerial {
public:
  std::vector<uint8_t> tx, rx;
  int starving = 0;
  void begin(unsigned long, unsigned) {}
  int read() override {
    if (rx.empty()) {
      if (starving) --starving, rig_us += RIG_TIMEOUT_US / 2;
      return -1;
    }
    const int v = rx.front();
    rx.erase(rx.begin());
    return v;
  }
  size_t write(const unsigned char *d, size_t n) override { tx.insert(tx.end(), d, d + n); return n; }
  using HardwareSerial::write;
  void flush() override {
    uint8_t reply[256];
    int n = 0;
    if (tx.size() >= 5 && tx[2] != 0xFE) rig_bus_check();
    if (tx.size() >= 5 && tx[2] == 0xFE && tx[4] == 0x83) rig_bus_check();
    rig_servo_packet(tx.data(), int(tx.size()), reply, &n);
    // No answer that SCServo waits for: a READ or anything to a missing servo, a write to a deaf one.
    const bool waits = tx.size() >= 5 && tx[2] != 0xFE &&
                       (tx[4] == 0x02 || !rig_servo_present(tx[2]) || rig_servo_deaf(tx[2]));
    if (!n && waits) starving = 2;
    rx.insert(rx.end(), reply, reply + n);
    tx.clear();
  }
};

extern FakeUsb Serial;
extern RigBus Serial4;
