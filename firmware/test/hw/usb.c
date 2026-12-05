// USB bring-up: echoes what it receives, upper-cased, and prints a line every second with the
// uptime and how much write() could take. Checks enumeration, both directions and the flush timer.
// '!' dereferences NULL: a DEV build must then show up as the bootloader.
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "usb_serial.h"

static void print(const char *s) { usb_serial_write(s, strlen(s)); }

int main(void) {
  led_init();
  usb_init();
  uint32_t last = 0, last_cycles = 0;
  for (;;) {
    led_set(millis() / 250 % 2);
    int c = usb_serial_read();
    if (c == '!') *(volatile int *)0 = 1;
    if (c >= 0) {
      char ch = toupper(c);
      usb_serial_write(&ch, 1);
    }
    if (millis() - last >= 1000 && usb_serial_connected()) {
      last = millis();
      static char crash[200];
      static bool have_crash, checked;
      if (!checked) have_crash = crash_report(crash, sizeof crash), checked = true;
      if (have_crash) print("last reset: "), print(crash), print("\n");
      const uint32_t c = cycles();
      char b[128];
      snprintf(b, sizeof b, "t=%lu ms us=%lu room=%d avail=%d cpu=%lu Hz %.3f\n", (unsigned long)millis(),
               (unsigned long)micros(), usb_serial_write_room(), usb_serial_available(),
               (unsigned long)(c - last_cycles), 3.14159);
      last_cycles = c;
      print(b);
    }
  }
}
