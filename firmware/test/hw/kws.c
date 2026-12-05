// Voice pipeline on the Teensy, without the microphone. Keys:
//   'B'  times the network (kws_window + kws_classify) 20 times, then again with the microphone's
//        DMA running into its DTCM ring, then again with a 990 us busy interrupt every 2 ms (the
//        control cycle's load), and prints min/max microseconds of each
//   'P'  times the per-block feature processing (listen()'s part, without the network): 375 blocks
//        (1 s of audio) of a test tone, as the Arduino sketch in the README's comparison
//   'S'  then raw 48 kHz int16 samples: runs main.c's listen()/infer() pipeline on them (test/kws/
//        pipe.h) and prints a line per network run, to compare with test/kws/pc.c on the PC
#include "../kws/pipe.h"
#include "audio.h"
#include "board.h"
#include "usb_serial.h"

static void out(const char *line) {
  for (int n = strlen(line); n > 0;) {
    const int k = usb_serial_write(line, n);
    line += k, n -= k;
  }
}

static void bench(const char *what) {
  uint32_t lo = 0xFFFFFFFF, hi = 0;
  for (int i = 0; i < 20; ++i) {
    const uint32_t c0 = cycles();
    kws_window(&stream, window);
    kws_classify(window, probs);
    const uint32_t c = cycles() - c0;
    if (c < lo) lo = c;
    if (c > hi) hi = c;
  }
  char b[120];
  snprintf(b, sizeof b, "network %s: %.1f .. %.1f us\n", what, lo / (F_CPU / 1e6), hi / (F_CPU / 1e6));
  out(b);
}

static void busy(void) { delay_us(990); }

static void bench_blocks(void) {
  static int16_t x[128];
  uint32_t total = 0;
  for (int b = 0; b < 375; ++b) {
    for (int i = 0; i < 128; ++i) x[i] = (int16_t)(8000 * ((b * 128 + i) % 109 < 54 ? 1 : -1));
    const uint32_t c0 = cycles();
    for (int i = 0; i < 128; i++) {
      float y;
      if (kws_push48k(&stream, x[i] / 32768.0f, &y)) since_infer += kws_push16k(&stream, y);
    }
    total += cycles() - c0;
  }
  since_infer = 0;
  char b[80];
  snprintf(b, sizeof b, "features for 1 s of audio: %.1f us (%.2f %% CPU)\n", total / (F_CPU / 1e6), total / (F_CPU / 100.0));
  out(b);
}

int main(void) {
  usb_init();
  pipe_init();
  int mode = 0, have = 0;
  uint8_t lo = 0;
  int16_t block[128];
  int fill = 0;
  for (;;) {
    const int c = usb_serial_read();
    if (c < 0) continue;
    if (mode == 0 && c == 'B') {
      bench("alone");
      audio_init();
      delay_ms(100);
      bench("with the mic DMA running");
      control_timer_start(busy, 2000);
      bench("with a 990 us interrupt every 2 ms too");
    } else if (mode == 0 && c == 'P') {
      bench_blocks();
    } else if (mode == 0 && c == 'S') {
      mode = 1;
    } else if (mode == 1) {
      if (!have) {
        lo = c, have = 1;
        continue;
      }
      have = 0;
      block[fill++] = (int16_t)(lo | c << 8);
      if (fill == 128) {
        fill = 0;
        pipe_block(block);
      }
    }
  }
}
