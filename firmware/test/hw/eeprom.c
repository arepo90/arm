// Hardware test of eeprom.c, read-only (it never writes the flash): make APP=test/hw/eeprom.c upload,
// then open the USB serial port; any key prints it again. Shows how many records each of the 63
// EEPROM sectors holds, the first 600 bytes of the EEPROM, and the del2 settings record at 0 (what
// ../teensy's del2 saved): magic "DEL2", layout version (expect 3), size (expect the size below),
// and whether the CRC over the settings matches. With the user's saved calibration: CRC ok.

#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "eeprom.h"
#include "handctl.h"
#include "handin.h"
#include "usb_serial.h"

// del2's Stored (../teensy/src/del2/main.cpp), field for field: kCount 3 servos, kPoses 2.
struct settings {
  hc_params params;
  float duty_sign, current_sign, current_supply, rate_hz;
  int8_t dir[3];
  float theta_max[3];
  hc_table table[3];
  float pose[2][3];
  float in_voice, in_emg, in_hall, autostart, voice_threshold;
  hi_hall_params hall;
  hi_emg_params emg;
  float home_speed, home_tau, home_travel, home_stall, home_push, home_margin, home_tolerance, home_cal;
};
struct stored {
  uint32_t magic;
  uint16_t version, size;
  struct settings settings;
  uint32_t crc;
};

static uint32_t crc32(const uint8_t *data, size_t n) {  // as del2's
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) crc = crc >> 1 ^ (0xEDB88320 & -(crc & 1));
  }
  return ~crc;
}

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

static uint8_t ee[EEPROM_SIZE];

static void report(void) {
  print("\r\n---- EEPROM emulation: 63 sectors at 0x607C0000 ----\r\n");
  int in_use = 0;
  uint32_t records = 0;
  for (int s = 0; s < 63; ++s) {
    const uint16_t *p = (const uint16_t *)(0x607C0000 + s * 4096);
    int n = 0;
    while (n < 2048 && p[n] != 0xFFFF) ++n;
    if (n) ++in_use;
    records += n;
    print("%2d:%4d%s", s, n, s % 9 == 8 ? "\r\n" : "  ");
  }
  print("sectors in use %d, records %lu (2048 fill a sector)\r\n", in_use, (unsigned long)records);

  uint32_t t = micros();
  eeprom_read(0, ee, sizeof ee);
  t = micros() - t;
  print("eeprom_read of all %d bytes: %lu us\r\n", EEPROM_SIZE, (unsigned long)t);
  for (int a = 0; a < EEPROM_SIZE; a += 16) {
    char line[80];
    int n = snprintf(line, sizeof line, "%04X:", a);
    for (int i = 0; i < 16 && a + i < EEPROM_SIZE; ++i) n += snprintf(line + n, sizeof line - n, " %02X", ee[a + i]);
    print("%s\r\n", line);
  }

  struct stored st;
  memcpy(&st, ee, sizeof st);
  print("magic 0x%08lX (%s), version %u (expect 3), size %u (this layout: %u)\r\n", (unsigned long)st.magic,
        st.magic == 0x44454C32 ? "DEL2" : "not DEL2", st.version, st.size, (unsigned)sizeof st);
  if (st.size == sizeof st) {
    const uint32_t crc = crc32((const uint8_t *)&st.settings, sizeof st.settings);
    print("crc stored 0x%08lX, computed 0x%08lX: %s\r\n", (unsigned long)st.crc, (unsigned long)crc,
          crc == st.crc ? "MATCH" : "MISMATCH");
    if (crc == st.crc) {
      for (int i = 0; i < 3; ++i)
        print("M%d: dir %d, closed limit %.4f rad\r\n", i + 1, st.settings.dir[i], (double)st.settings.theta_max[i]);
    }
  } else if (st.size >= 12 && st.size <= EEPROM_SIZE) {  // another layout: settings between header and crc
    uint32_t stored_crc;
    memcpy(&stored_crc, ee + st.size - 4, 4);
    const uint32_t crc = crc32(ee + 8, st.size - 12);
    print("other layout: crc stored 0x%08lX, computed 0x%08lX: %s\r\n", (unsigned long)stored_crc,
          (unsigned long)crc, crc == stored_crc ? "MATCH" : "MISMATCH");
  } else {
    print("no settings record\r\n");
  }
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
