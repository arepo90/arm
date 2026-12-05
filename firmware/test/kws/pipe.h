// The voice pipeline of src/main.c's listen() and infer(), fed 128-sample blocks at 48 kHz; one
// line per network run: run number, detected class (-1 none), score, snr, wake event, and every
// probability as its float bits, so the Teensy and the PC build can be compared exactly.
// Shared by test/hw/kws.c (Teensy) and test/kws/pc.c (PC); out() prints a line.
#include <stdio.h>
#include <string.h>

#include "kws.h"

static void out(const char *line);

static kws_stream_t stream;
static kws_detector_t detector;
static kws_wake_t wake;
static float window[KWS_NFRAMES * KWS_NMEL], probs[KWS_NCLASSES];
static int since_infer, runs;

static void pipe_init(void) {
  kws_stream_reset(&stream);
  kws_detector_init(&detector);
  kws_wake_init(&wake);
  detector.threshold = 0.7f;
}

static void pipe_infer(void) {
  kws_window(&stream, window);
  kws_classify(window, probs);
  const float snr = kws_window_peak_db(&stream) - stream.noise_db;
  float score = 0;
  const int k = kws_detect(&detector, probs, snr, &score);
  const int event = kws_wake_step(&wake, &detector, k);
  char b[40 + 9 * KWS_NCLASSES];
  int n = snprintf(b, sizeof b, "R %d %d %.4f %.2f %d", runs++, k, score, snr, event);
  for (int i = 0; i < KWS_NCLASSES; ++i) {
    uint32_t bits;
    memcpy(&bits, &probs[i], 4);
    n += snprintf(b + n, sizeof b - n, " %08lX", (unsigned long)bits);
  }
  snprintf(b + n, sizeof b - n, "\n");
  out(b);
}

static void pipe_block(const int16_t *x) {  // as listen(): (l + r) / 32768 with r = 0
  for (int i = 0; i < 128; i++) {
    float y;
    if (kws_push48k(&stream, x[i] / 32768.0f, &y)) since_infer += kws_push16k(&stream, y);
  }
  if (since_infer >= KWS_INFER_EVERY) {
    since_infer = 0;
    pipe_infer();
  }
}
