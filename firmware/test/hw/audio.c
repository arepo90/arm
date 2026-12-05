// Hardware test of audio.c: make APP=test/hw/audio.c upload, then open the USB serial port.
// Every 500 ms: blocks read and dropped, the sample rate measured since the first block (expect
// 48000), the SAI's FIFO error flag (expect 0), and per channel the min / max / mean / RMS of the
// samples of the last 500 ms. With the mic quiet, both channels near 0 (or one exactly 0: L/R may
// float); speaking or tapping near the mic must raise the RMS of the channel(s) with data.

#include <math.h>
#include <stdio.h>

#include "audio.h"
#include "board.h"
#include "usb_serial.h"

struct stats {
  int min, max;
  int64_t sum, sum2;
};

static void add(struct stats *s, const int16_t *x) {
  for (int i = 0; i < AUDIO_BLOCK; ++i) {
    if (x[i] < s->min) s->min = x[i];
    if (x[i] > s->max) s->max = x[i];
    s->sum += x[i];
    s->sum2 += x[i] * x[i];
  }
}

static int print_stats(char *out, int room, const char *name, const struct stats *s, uint32_t n) {
  if (!n) return snprintf(out, room, "  %s -", name);
  const double mean = (double)s->sum / n, rms = sqrt((double)s->sum2 / n);
  return snprintf(out, room, "  %s min %6d max %6d mean %8.1f rms %8.1f", name, s->min, s->max, mean, rms);
}

int main(void) {
  usb_init();
  led_init();
  audio_init();
  uint32_t blocks = 0, interval_blocks = 0, first_us = 0, last_us = 0, next_ms = millis() + 500;
  struct stats l = {32767, -32768, 0, 0}, r = l;
  bool led = false;
  for (;;) {
    int16_t left[AUDIO_BLOCK], right[AUDIO_BLOCK];
    while (audio_read(left, right)) {
      const uint32_t now = micros();
      if (!blocks) first_us = now;
      last_us = now;
      ++blocks;
      ++interval_blocks;
      add(&l, left);
      add(&r, right);
    }
    if ((int32_t)(millis() - next_ms) < 0) continue;
    next_ms += 500;
    led_set(led = !led);
    // Rate: blocks after the first one (read or skipped) over the time since it.
    const uint32_t got = blocks + audio_dropped();
    const double rate = got > 1 ? (got - 1) * (double)AUDIO_BLOCK * 1e6 / (last_us - first_us) : 0;
    char line[256];
    int n = snprintf(line, sizeof line, "blocks %lu dropped %lu rate %.1f fifo_err %d |", (unsigned long)blocks,
                     (unsigned long)audio_dropped(), rate, !!(I2S1_RCSR & I2S_RCSR_FEF));
    n += print_stats(line + n, sizeof line - n, "L", &l, interval_blocks * AUDIO_BLOCK);
    n += print_stats(line + n, sizeof line - n, "R", &r, interval_blocks * AUDIO_BLOCK);
    n += snprintf(line + n, sizeof line - n, "\r\n");
    if (usb_serial_connected()) usb_serial_write(line, n);
    interval_blocks = 0;
    l = r = (struct stats){32767, -32768, 0, 0};
  }
}
