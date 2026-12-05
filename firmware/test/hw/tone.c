// Hardware test: can the servos beep? make APP=test/hw/tone.c upload, open the USB serial port, send
// lines. Nothing moves until a command. A tone puts the servos in PWM mode (as del2's activate():
// register 44 = 0, mode 2, torque on), writes a square wave of duty +A / -A (mean 0: the fingers
// stay) by SYNC_WRITE at twice the frequency, then duty 0, torque off, mode 0 (as del2's
// free_servo()). The duty is capped at 30 %; a servo under 6.0 V isn't driven.
//   t <Hz> <ms> <duty permille> [servos, e.g. 13]   one tone (default all three)
//   seq                                            the sweep: pitch, then loudness, then each servo
//   low                                            80..300 Hz at 15 % and 25 % (after seq: only
//                                                  the lowest buzzed, 1 kHz moved the fingers)
// Each tone prints its number, what it played, how fast the writes really went (a SYNC_WRITE to
// three servos takes ~170 us, so above ~2.5 kHz the tone comes out lower) and how far each servo
// turned meanwhile (degrees at the output; the duty's mean is 0, so it shouldn't).

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "servo_bus.h"
#include "usb_serial.h"

#define DUTY_MAX 300  // permille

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

static void sync_duty(const uint8_t *ids, int count, int permille) {
  uint8_t data[6];
  const uint16_t v = (uint16_t)(abs(permille) | (permille < 0 ? 1 << 10 : 0));  // register 44: bit 10 = direction
  for (int i = 0; i < count; ++i) data[2 * i] = v & 0xFF, data[2 * i + 1] = v >> 8;
  servo_sync_write(ids, count, 44, data, 2);
}

static int tones = 0;

// Register 56 (sign-magnitude, bit 15), in counts; NO_POSITION if it didn't answer.
#define NO_POSITION (-1 << 20)
static int position(uint8_t id) {
  const int v = servo_read_word(id, 56);
  return v < 0 ? NO_POSITION : v & 0x8000 ? -(v & 0x7FFF) : v;
}

static void tone(int hz, int ms, int permille, const char *which) {
  uint8_t ids[3];
  int count = 0;
  if (hz < 20 || hz > 5000 || ms < 1 || ms > 2000 || permille < 0) {
    print("? t <20..5000 Hz> <1..2000 ms> <duty permille> [servos]\r\n");
    return;
  }
  if (permille > DUTY_MAX) permille = DUTY_MAX;
  for (const char *p = which; *p && count < 3; ++p) {
    if (*p < '1' || *p > '3') continue;
    const uint8_t id = (uint8_t)(*p - '0');
    const int volts10 = servo_read_byte(id, 62);
    if (volts10 < 60) {
      print("  M%u: %s; not driven\r\n", id, volts10 < 0 ? "no answer" : "under 6.0 V");
      continue;
    }
    servo_write_word(id, 44, 0, true);
    servo_write_byte(id, 33, 2, true);
    servo_write_byte(id, 40, 1, true);
    ids[count++] = id;
  }
  int before[3];
  for (int i = 0; i < count; ++i) before[i] = position(ids[i]);
  if (!count) return;
  const uint32_t half_us = 500000u / (uint32_t)hz;
  const uint32_t t0 = micros();
  uint32_t next = t0, writes = 0;
  int sign = 1;
  while (micros() - t0 < (uint32_t)ms * 1000u) {
    sync_duty(ids, count, sign * permille);
    sign = -sign;
    ++writes;
    next += half_us;
    while ((int32_t)(micros() - next) < 0) {
    }
  }
  const uint32_t took = micros() - t0;
  sync_duty(ids, count, 0);
  for (int i = 0; i < count; ++i) {
    servo_write_byte(ids[i], 40, 0, true);
    servo_write_byte(ids[i], 33, 0, true);
  }
  char moved[64] = "";
  for (int i = 0; i < count; ++i) {
    const int after = position(ids[i]);
    const int step = before[i] == NO_POSITION || after == NO_POSITION ? 0 : ((after - before[i]) % 4096 + 6144) % 4096 - 2048;
    snprintf(moved + strlen(moved), sizeof moved - strlen(moved), " M%u %+.1f", ids[i], step * 360.0f / 4096);
  }
  print("#%d: %d Hz, %d ms, duty %d.%d %%: came out %lu Hz; turned (deg)%s\r\n", ++tones, hz, ms, permille / 10,
        permille % 10, (unsigned long)((uint64_t)writes * 500000u / took), moved);
}

// The low buzz: 80..300 Hz at 15 % and 25 %, all three, 0.3 s each, 0.5 s apart.
static void low(void) {
  static const int PITCH[] = {80, 100, 150, 200, 300};
  static const int LOUD[] = {150, 250};
  for (size_t k = 0; k < 2; ++k) {
    print("duty %d %%:\r\n", LOUD[k] / 10);
    for (size_t i = 0; i < sizeof PITCH / sizeof PITCH[0]; ++i) tone(PITCH[i], 300, LOUD[k], "123"), delay_ms(500);
  }
  print("done\r\n");
}

// Pitch at 10 %, loudness at 1 kHz, then each servo alone at 1 kHz 15 %: 0.3 s each, 0.5 s apart.
static void sequence(void) {
  static const int PITCH[] = {100, 200, 400, 800, 1200, 1600, 2000, 2500};
  static const int LOUD[] = {50, 100, 200, 300};
  print("pitch (all three, 10 %%):\r\n");
  for (size_t i = 0; i < sizeof PITCH / sizeof PITCH[0]; ++i) tone(PITCH[i], 300, 100, "123"), delay_ms(500);
  print("loudness (all three, 1 kHz):\r\n");
  for (size_t i = 0; i < sizeof LOUD / sizeof LOUD[0]; ++i) tone(1000, 300, LOUD[i], "123"), delay_ms(500);
  print("each servo (1 kHz, 15 %%):\r\n");
  tone(1000, 300, 150, "1"), delay_ms(500);
  tone(1000, 300, 150, "2"), delay_ms(500);
  tone(1000, 300, 150, "3");
  print("done\r\n");
}

int main(void) {
  led_init();
  usb_init();
  servo_bus_init();
  static const uint8_t ALL[] = {1, 2, 3};
  sync_duty(ALL, 3, 0);  // zero duty first, as del2 at boot
  char line[64];
  int n = 0;
  bool shown = false;
  for (;;) {
    led_set(millis() / 500 % 2);
    if (!usb_serial_connected()) {
      shown = false;
      continue;
    }
    if (!shown) {
      delay_ms(100);
      print("tone test: t <Hz> <ms> <duty permille> [servos] | seq | low\r\n");
      shown = true;
    }
    const int c = usb_serial_read();
    if (c < 0) continue;
    if (c != '\n' && c != '\r') {
      if (n < (int)sizeof line - 1) line[n++] = (char)c;
      continue;
    }
    line[n] = '\0';
    n = 0;
    if (!strcmp(line, "seq")) {
      sequence();
    } else if (!strcmp(line, "low")) {
      low();
    } else if (line[0] == 't' && line[1] == ' ') {
      int hz = 0, ms = 0, permille = 0;
      char which[8] = "123";
      if (sscanf(line + 2, "%d %d %d %7s", &hz, &ms, &permille, which) >= 3) tone(hz, ms, permille, which);
      else print("? t <Hz> <ms> <duty permille> [servos]\r\n");
    } else if (line[0]) {
      print("? t <Hz> <ms> <duty permille> [servos] | seq\r\n");
    }
  }
}
