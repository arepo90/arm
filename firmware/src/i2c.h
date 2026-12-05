// I2C master on the LPI2C peripherals: bus 1 is the Arduino build's Wire (pins 19 SCL / 18 SDA,
// the hall sensor), bus 4 its Wire2 (pins 24 SCL / 25 SDA, the display's ESP32). Internal 22 kOhm
// pull-ups on, as the Teensy's Wire (no external ones: ../teensy README section 3). Blocking.
#pragma once

#include <stdbool.h>
#include <stdint.h>

enum { I2C_BUS1 = 1, I2C_BUS4 = 4 };

// Results, the numbers Arduino's Wire.endTransmission() returns (the firmware reports them).
enum {
  I2C_OK = 0,
  I2C_TOO_LONG = 1,     // more data than fits
  I2C_ADDR_NACK = 2,    // address not acknowledged
  I2C_DATA_NACK = 3,    // data not acknowledged
  I2C_OTHER = 4,        // bus stuck, arbitration lost, or timed out (~50 ms)
};

void i2c_init(int bus, uint32_t hz);  // 100000, 400000 or 1000000

// Writes n bytes to addr; with stop false, ends with no STOP (for a repeated start: a read follows).
int i2c_write(int bus, uint8_t addr, const uint8_t *data, int n, bool stop);

// Reads n bytes from addr, then STOP. Returns how many arrived (n, or 0 if not acknowledged).
int i2c_read(int bus, uint8_t addr, uint8_t *data, int n);
