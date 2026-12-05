// Runs the firmware's kws library (lib/kws) on the PC.
//   host_test clip16k < clips.raw > out.f32   int16 clips of 16000 samples -> feats + probs per clip
//   host_test clip48k < clips.raw > out.f32   int16 clips of 48000 samples -> feats + probs per clip
//   host_test stream [threshold min_snr_db smooth infer_every] < audio.raw   int16 16 kHz audio ->
//       detections, like the firmware: "<t> s DET <word> <score> <snr dB> <event>", where event is
//       what the wake gate made of it: command, wake, ignored (a command while asleep) or - (the
//       wake word while awake)
//   host_test probs16k|probs48k < audio.raw > probs.f32   int16 audio -> the probabilities of every
//       network run, like the firmware's replay mode
//   host_test net8 < inputs.s8 > logits.s8   int8 networks: quantized inputs (KWS_NFRAMES x KWS_NMEL
//       bytes each) -> int8 logits, straight through kws_net_q8()
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kws.h"

static kws_stream_t s;
static float win[KWS_NFRAMES * KWS_NMEL], probs[KWS_NCLASSES];

int main(int argc, char **argv) {
  if (argc < 2) return 1;
  const char *mode = argv[1];
  static short buf[48000];
  if (!strcmp(mode, "clip16k") || !strcmp(mode, "clip48k")) {
    int n = mode[4] == '1' ? 16000 : 48000;
    while (fread(buf, 2, n, stdin) == (size_t)n) {
      kws_stream_reset(&s);
      float y;
      if (n == 16000) {
        for (int i = 0; i < KWS_WIN - KWS_HOP; i++) kws_push16k(&s, 0);  // aligns frames with training
        for (int i = 0; i < n; i++) kws_push16k(&s, buf[i] / 32768.0f);
      } else {
        for (int i = 0; i < n; i++)
          if (kws_push48k(&s, buf[i] / 32768.0f, &y)) kws_push16k(&s, y);
      }
      kws_window(&s, win);
      kws_classify(win, probs);
      fwrite(win, sizeof(win), 1, stdout);
      fwrite(probs, sizeof(probs), 1, stdout);
    }
  } else if (!strcmp(mode, "net8")) {
    static int8_t in[KWS_NFRAMES * KWS_NMEL];
    int8_t logits[KWS_NCLASSES];
    while (fread(in, sizeof(in), 1, stdin) == 1) {
      if (kws_net_q8(in, logits) != 0) return 2;
      fwrite(logits, sizeof(logits), 1, stdout);
    }
  } else if (!strcmp(mode, "probs16k") || !strcmp(mode, "probs48k")) {
    int is48 = mode[5] == '4', frames = 0;
    kws_stream_reset(&s);
    short x;
    while (fread(&x, 2, 1, stdin) == 1) {
      float v = x / 32768.0f, y;
      if (is48 && !kws_push48k(&s, v, &y)) continue;
      if (!kws_push16k(&s, is48 ? y : v) || ++frames % KWS_INFER_EVERY) continue;
      kws_window(&s, win);
      kws_classify(win, probs);
      fwrite(probs, sizeof(probs), 1, stdout);
    }
  } else if (!strcmp(mode, "stream")) {
    kws_detector_t det;
    kws_wake_t wake;
    static const char *const events[] = {"-", "wake", "command", "ignored", "-"};
    setvbuf(stdout, NULL, _IOLBF, 0);  // a line per detection as it happens (voice.py record --detect)
    kws_stream_reset(&s);
    kws_detector_init(&det);
    kws_wake_init(&wake);
    int every = KWS_INFER_EVERY;
    if (argc >= 5) {
      det.threshold = atof(argv[2]);
      det.min_snr_db = atof(argv[3]);
      det.smooth = atoi(argv[4]);
    }
    if (argc >= 6) {
      every = atoi(argv[5]);
      det.refractory = det.refractory * KWS_INFER_EVERY / every;  // same times in seconds
      wake.window = wake.window * KWS_INFER_EVERY / every;
      wake.wake_cooldown = wake.wake_cooldown * KWS_INFER_EVERY / every;
    }
    long t = 0;
    int frames = 0;
    short x;
    while (fread(&x, 2, 1, stdin) == 1) {
      t++;
      if (!kws_push16k(&s, x / 32768.0f) || ++frames % every) continue;
      kws_window(&s, win);
      kws_classify(win, probs);
      float snr = kws_window_peak_db(&s) - s.noise_db, score;
      int k = kws_detect(&det, probs, snr, &score);
      int ev = kws_wake_step(&wake, &det, k);
      if (k >= 0) printf("%8.2f s DET %s %.2f %.0f %s\n", t / 16000.0, kws_labels[k], score, snr, events[ev]);
    }
  }
  return 0;
}
