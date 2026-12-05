// Hardware test of servo_bus.c that only reads: make APP=test/hw/servo_scan.c upload, open the USB
// serial port; any key runs it again. It sends only PING and READ (never a write: nothing moves).
// Pings IDs 0..10; for each that answers, one READ of registers 56..70 (position, speed, load,
// voltage, temperature, alarm, current) with its time, the mode (33), torque enable (40) and
// response level (8), then 200 more block READs: failures and min/avg/max time. Last, a READ of an
// absent ID.
// Expect: IDs 1, 2, 3 answer, as themselves; the block READ ~0.3 ms (8 bytes out, 21 back at 1 Mbps,
// plus the servo's return delay), 0 failures; position/voltage/temperature plausible (voltage ~50
// on the 5 V supply); the absent ID fails in ~1.6 ms (the request, then SERVO_TIMEOUT_US).

#include <stdarg.h>
#include <stdio.h>

#include "board.h"
#include "servo_bus.h"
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
static int sign_magnitude(int v, int sign) { return v & sign ? -(v & (sign - 1)) : v; }

static void report(void) {
  print("\r\n---- servo bus scan (pin 17, 1 Mbps), reads only ----\r\n");
  servo_bus_init();
  for (int id = 0; id <= 10; ++id) {
    uint32_t c = cycles();
    const int got = servo_ping(id);
    const uint32_t ping_us = us_since(c);
    if (got < 0) {
      print("ID %2d: no answer (%lu us)\r\n", id, (unsigned long)ping_us);
      continue;
    }
    uint8_t b[15];
    c = cycles();
    const int n = servo_read(id, 56, b, sizeof b);
    const uint32_t read_us = us_since(c);
    print("ID %2d: ping -> %d in %lu us; READ 56..70: %d bytes in %lu us\r\n", id, got,
          (unsigned long)ping_us, n, (unsigned long)read_us);
    if (n == sizeof b) {
#define WORD(reg) (b[(reg) - 56] | b[(reg) - 55] << 8)
      print("       position %d, speed %d, load %d, voltage %u (0.1 V), temperature %u C, alarm 0x%02X, "
            "current %d (6.5 mA)\r\n",
            sign_magnitude(WORD(56), 0x8000), sign_magnitude(WORD(58), 0x8000), sign_magnitude(WORD(60), 0x400),
            b[62 - 56], b[63 - 56], b[65 - 56], sign_magnitude(WORD(69), 0x8000));
    }
    c = cycles();
    const int mode = servo_read_byte(id, 33), torque = servo_read_byte(id, 40), level = servo_read_byte(id, 8);
    const uint32_t three_us = us_since(c);
    const int pos = servo_read_word(id, 56);
    print(
        "       mode %d, torque enable %d, response level %d (3 byte READs in %lu us); position word %d\r\n",
        mode, torque, level, (unsigned long)three_us, pos < 0 ? pos : sign_magnitude(pos, 0x8000));
    uint32_t min_us = ~0u, max_us = 0, sum_us = 0;
    int failed = 0;
    for (int i = 0; i < 200; ++i) {
      c = cycles();
      failed += servo_read(id, 56, b, sizeof b) != sizeof b;
      const uint32_t us = us_since(c);
      if (us < min_us) min_us = us;
      if (us > max_us) max_us = us;
      sum_us += us;
    }
    print("       200 block READs: %d failed; %lu / %lu / %lu us (min/avg/max)\r\n", failed,
          (unsigned long)min_us, (unsigned long)(sum_us / 200), (unsigned long)max_us);
  }
  uint8_t b[15];
  const uint32_t c = cycles();
  const int n = servo_read(99, 56, b, sizeof b);
  print("absent ID 99: READ 56..70 returned %d in %lu us (SERVO_TIMEOUT_US %d)\r\n", n,
        (unsigned long)us_since(c), SERVO_TIMEOUT_US);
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
