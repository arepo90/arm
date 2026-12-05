// lib/kws stand-in for both firmwares (built once against each one's kws.h): no network, the
// detections and wake word events come from the rig's script, at the network's pace (every
// KWS_INFER_EVERY frames of the 48 kHz blocks the firmware feeds in).
#include <string.h>

#include "kws.h"
#include "rig.h"

const char *const kws_labels[KWS_NCLASSES] = {KWS_LABEL_NAMES};
const char *const kws_model_arch = "rig_stub";
const long kws_model_macs = 1;
const int kws_model_int8 = 1;
int kws_error = 0;

static int n48, n16;
static const rig_voice_t *pending;

void kws_stream_reset(kws_stream_t *s) {
  memset(s, 0, sizeof *s);
  s->noise_db = -60;
}
int kws_push48k(kws_stream_t *s, float x, float *out16k) {
  (void)s;
  *out16k = x;
  return ++n48 % 3 == 0;
}
int kws_push16k(kws_stream_t *s, float x) {
  (void)s, (void)x;
  return ++n16 % KWS_HOP == 0;
}
void kws_window(const kws_stream_t *s, float out[KWS_NFRAMES * KWS_NMEL]) { (void)s, (void)out; }
float kws_window_peak_db(const kws_stream_t *s) { (void)s; return -18.5f; }
void kws_classify(const float *feats, float probs[KWS_NCLASSES]) { (void)feats, memset(probs, 0, KWS_NCLASSES * 4); }
void kws_detector_init(kws_detector_t *d) {
  memset(d, 0, sizeof *d);
  d->threshold = 0.5f;
}
int kws_detect(kws_detector_t *d, const float probs[KWS_NCLASSES], float snr_db, float *score) {
  (void)d, (void)probs, (void)snr_db;
  pending = rig_voice_due();
  *score = pending ? 0.93f : 0.11f;
  return pending ? pending->word : -1;
}
void kws_wake_init(kws_wake_t *w) {
  memset(w, 0, sizeof *w);
  w->window = 19;
}
int kws_wake_step(kws_wake_t *w, kws_detector_t *d, int detected) {
  (void)d, (void)detected;
  if (pending) {
    const int e = pending->event;
    if (pending->word >= 0) w->word = pending->word;
    w->awake = pending->awake;
    pending = 0;
    return e;
  }
  if (w->awake > 0 && --w->awake == 0) return KWS_EV_TIMEOUT;
  return KWS_EV_NONE;
}
