// Board check: the control timer (500 Hz, PRIO_CONTROL), control_lock(), and the watchdog.
// Prints once a second: interrupts run, min/max period between them, and how long a locked
// section held one off. Keys: 'l' holds the lock 5 ms (the next interrupt must wait, then run),
// 'b' busy-waits 3 ms inside the interrupt (millis() must keep counting: SysTick is above it),
// 'w' stops feeding the watchdog (100 ms): the Teensy must reset.
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "usb_serial.h"

static volatile uint32_t runs, last_us, min_us = 0xFFFFFFFF, max_us, busy_ms_seen;
static volatile bool busy;

static void control(void) {
  const uint32_t now = micros();
  if (last_us) {
    const uint32_t d = now - last_us;
    if (d < min_us) min_us = d;
    if (d > max_us) max_us = d;
  }
  last_us = now;
  runs = runs + 1;
  if (busy) {
    busy = false;
    const uint32_t ms0 = millis();
    delay_us(3000);
    busy_ms_seen = millis() - ms0;
  }
}

static void say(const char *s) { usb_serial_write(s, strlen(s)); }

int main(void) {
  usb_init();
  led_init();
  const bool wd = watchdog_start(100);
  control_timer_start(control, 2000);
  bool feed = true;
  uint32_t last = 0;
  char b[160];
  for (;;) {
    if (feed) watchdog_feed();
    led_set(millis() / 500 % 2);
    const int c = usb_serial_read();
    if (c == 'l') {
      const uint32_t r0 = runs, saved = control_lock();
      delay_us(5000);
      const uint32_t during = runs - r0;
      control_unlock(saved);
      delay_us(10);
      snprintf(b, sizeof b, "lock 5 ms: %lu interrupts ran during it, %lu right after\n", (unsigned long)during,
               (unsigned long)(runs - r0 - during));
      say(b);
    } else if (c == 'b') {
      busy = true;
    } else if (c == 'w') {
      say("not feeding the watchdog\n");
      usb_serial_flush();
      feed = false;
    }
    if (busy_ms_seen) {
      snprintf(b, sizeof b, "3 ms busy in the interrupt: millis() advanced %lu\n", (unsigned long)busy_ms_seen);
      say(b);
      busy_ms_seen = 0;
    }
    if (millis() - last >= 1000 && usb_serial_connected()) {
      last = millis();
      const uint32_t saved = control_lock();
      snprintf(b, sizeof b, "t=%lu runs=%lu period min %lu max %lu us watchdog %s\n", (unsigned long)millis(),
               (unsigned long)runs, (unsigned long)min_us, (unsigned long)max_us, wd ? "on" : "FAILED");
      min_us = 0xFFFFFFFF;
      max_us = 0;
      control_unlock(saved);
      say(b);
    }
  }
}
