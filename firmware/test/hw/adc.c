// Hardware test of adc.c: make APP=test/hw/adc.c upload, open the USB serial port. Four times a
// second: 8 conversions of pin 38 (A14, the EMG input, ADC2), their min/max/mean and the time of each.
// Expect: pin 38 to GND reads 0..~5, to 3.3 V ~4090..4095, floating wanders; every conversion the
// same time, some tens of us (4 samples of 12 bits, long sample time, ADACK / 2), the same as
// analogRead() takes in the Arduino build.

#include <stdarg.h>
#include <stdio.h>

#include "adc.h"
#include "board.h"
#include "usb_serial.h"

static void print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void print(const char *fmt, ...) {
  char s[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(s, sizeof s, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof s - 1) n = sizeof s - 1;
  usb_serial_write(s, n);  // a line that doesn't fit is cut; the next one comes in 250 ms
}

int main(void) {
  led_init();
  usb_init();
  uint32_t c = cycles();
  adc_init();
  const uint32_t init_us = (cycles() - c) / (F_CPU / 1000000);
  uint32_t last = 0;
  for (;;) {
    led_set(millis() / 500 % 2);
    if (millis() - last < 250) continue;
    last = millis();
    if (!usb_serial_connected()) continue;
    uint16_t v[8];
    uint32_t us[8];
    for (int i = 0; i < 8; ++i) {
      c = cycles();
      v[i] = adc_read(ADC_PIN38);
      us[i] = (cycles() - c) * 100 / (F_CPU / 100000);  // 0.1 us
    }
    uint32_t sum = 0;
    uint16_t lo = 4095, hi = 0;
    for (int i = 0; i < 8; ++i) {
      sum += v[i];
      if (v[i] < lo) lo = v[i];
      if (v[i] > hi) hi = v[i];
    }
    print("t=%lu ms  pin 38: %u %u %u %u %u %u %u %u  min %u max %u mean %lu  us:", (unsigned long)last, v[0],
          v[1], v[2], v[3], v[4], v[5], v[6], v[7], lo, hi, (unsigned long)(sum / 8));
    for (int i = 0; i < 8; ++i) print(" %lu.%lu", (unsigned long)(us[i] / 10), (unsigned long)(us[i] % 10));
    print("  (init + calibration %lu us)\r\n", (unsigned long)init_us);
  }
}
