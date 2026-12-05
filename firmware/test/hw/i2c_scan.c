// Hardware test of i2c.c: make APP=test/hw/i2c_scan.c upload, then open the USB serial port; any
// key runs it again. On both buses, at 100 kHz, 400 kHz (del2's speed for both) and 1 MHz:
// probes 0x08..0x77 (an empty write, as Arduino's scanners) and lists who acknowledges, the
// results counted, and the time per probe. Then del2's transfers to absent devices, with their
// results and times: a display packet (84 bytes to 0x42 on bus 4) and a hall sensor read
// (register 0x00 without STOP, then 6 bytes, at 0x35 on bus 1).
// Expect, with nothing connected: no one acknowledges; every probe 2 (I2C_ADDR_NACK), in about
// 10 SCL periods (~105 us at 100 kHz, ~27 us at 400 kHz, ~12 us at 1 MHz), never 4 nor 50 ms;
// the packet 2 as fast, the hall write 2 and the read 0 bytes. Wire's error 4 means the bus is stuck.

#include <stdarg.h>
#include <stdio.h>

#include "board.h"
#include "i2c.h"
#include "usb_serial.h"

static void print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void print(const char *fmt, ...) {
  char s[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(s, sizeof s, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof s - 1) n = sizeof s - 1;
  const uint32_t start = millis();
  for (const char *p = s; n > 0 && millis() - start < 1000;) {
    const int k = usb_serial_write(p, n);
    p += k, n -= k;
  }
}

static uint32_t us_since(uint32_t c) { return (cycles() - c) / (F_CPU / 1000000); }

static void scan(int bus, uint32_t hz) {
  i2c_init(bus, hz);
  int count[5] = {0};
  uint32_t min_us = ~0u, max_us = 0, sum_us = 0;
  char acks[128] = "";
  int n = 0;
  for (int a = 0x08; a <= 0x77; ++a) {
    const uint32_t c = cycles();
    const int r = i2c_write(bus, a, NULL, 0, true);
    const uint32_t us = us_since(c);
    if (r >= 0 && r <= 4) ++count[r];
    if (us < min_us) min_us = us;
    if (us > max_us) max_us = us;
    sum_us += us;
    if (r == I2C_OK && n < (int)sizeof acks - 6) n += snprintf(acks + n, sizeof acks - n, " 0x%02X", a);
  }
  print("bus %d @ %7lu Hz: ack:%s | results 0:%d 2:%d 3:%d 4:%d | probe %lu / %lu / %lu us (min/avg/max)\r\n", bus,
        (unsigned long)hz, n ? acks : " none", count[0], count[2], count[3], count[4], (unsigned long)min_us,
        (unsigned long)(sum_us / (0x77 - 0x08 + 1)), (unsigned long)max_us);
}

static void report(void) {
  print("\r\n---- I2C scan (bus 1: pins 19/18, bus 4: pins 24/25) ----\r\n");
  const uint32_t speeds[3] = {100000, 400000, 1000000};
  for (int i = 0; i < 3; ++i) {
    scan(I2C_BUS1, speeds[i]);
    scan(I2C_BUS4, speeds[i]);
  }

  i2c_init(I2C_BUS4, 400000);
  i2c_init(I2C_BUS1, 400000);
  uint8_t packet[84] = {'C', 1, 0};
  uint32_t c = cycles();
  int r = i2c_write(I2C_BUS4, 0x42, packet, sizeof packet, true);
  print("display packet, bus 4, 0x42, 84 bytes: result %d in %lu us\r\n", r, (unsigned long)us_since(c));
  const int absent[3] = {0x08, 0x35, 0x77};
  for (int i = 0; i < 3; ++i) {
    c = cycles();
    r = i2c_write(I2C_BUS4, absent[i], packet, 1, true);
    print("bus 4, 0x%02X, 1 byte: result %d in %lu us\r\n", absent[i], r, (unsigned long)us_since(c));
  }
  const uint8_t reg = 0x00;
  uint8_t data[6];
  c = cycles();
  r = i2c_write(I2C_BUS1, 0x35, &reg, 1, false);
  print("hall, bus 1, 0x35: register write without STOP: result %d in %lu us\r\n", r, (unsigned long)us_since(c));
  c = cycles();
  r = i2c_read(I2C_BUS1, 0x35, data, sizeof data);
  print("hall, bus 1, 0x35: read 6: got %d in %lu us\r\n", r, (unsigned long)us_since(c));
  c = cycles();
  r = i2c_write(I2C_BUS1, 0x35, &reg, 1, true);
  print("bus 1 after them, 0x35, 1 byte: result %d in %lu us (still answering promptly)\r\n", r,
        (unsigned long)us_since(c));
}

int main(void) {
  led_init();
  usb_init();
  bool shown = false;
  for (;;) {
    led_set(millis() / 500 % 2);
    if (!usb_serial_connected()) {
      shown = false;
      continue;
    }
    const bool key = usb_serial_read() >= 0;
    if (!shown || key) {
      delay_ms(100);  // the terminal settles
      report();
      shown = true;
    }
  }
}
