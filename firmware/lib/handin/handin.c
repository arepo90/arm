/* Inputs for the hand's other control modes; see handin.h. */
#include "handin.h"

#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float lowpass(float y, float x, float tau, float dt) { return y + (x - y) * dt / (tau + dt); }

/* ---- TMAG5273 ---------------------------------------------------------------- */
enum {
  TMAG_DEVICE_CONFIG_1 = 0x00, /* CONV_AVG bits 4:2 */
  TMAG_DEVICE_CONFIG_2 = 0x01, /* OPERATING_MODE bits 1:0, 2 = continuous */
  TMAG_SENSOR_CONFIG_1 = 0x02, /* MAG_CH_EN bits 7:4, 7 = X, Y, Z */
  TMAG_SENSOR_CONFIG_2 = 0x03, /* X_Y_RANGE bit 1, Z_RANGE bit 0: 1 = the wider range */
  TMAG_DEVICE_ID = 0x0D,       /* VER bits 1:0 */
  TMAG_MANUFACTURER_ID = 0x0E, /* 0x5449, "TI", LSB first */
  TMAG_X_MSB_RESULT = 0x12,    /* X, Y, Z: 16-bit two's complement, MSB first */
};

int hi_tmag_init(hi_tmag *t) {
  uint8_t id[2], ver;
  if (t->read(t->ctx, t->addr, TMAG_MANUFACTURER_ID, id, 2)) return -1;
  if (id[0] != 0x49 || id[1] != 0x54) return -2;
  if (t->read(t->ctx, t->addr, TMAG_DEVICE_ID, &ver, 1)) return -1;
  t->version = ver & 3;
  /* Wider range: x1 parts +-80 mT, x2 parts +-266 mT. A magnet that comes
   * close saturates the narrower one first. */
  t->mt_per_lsb = (t->version == 2 ? 266.0f : 80.0f) / 32768.0f;
  const uint8_t config[4] = {
      2 << 2, /* DEVICE_CONFIG_1: 4x averaging */
      2,      /* DEVICE_CONFIG_2: continuous conversions */
      7 << 4, /* SENSOR_CONFIG_1: X, Y, Z */
      3,      /* SENSOR_CONFIG_2: wider X/Y and Z ranges */
  };
  if (t->write(t->ctx, t->addr, TMAG_DEVICE_CONFIG_1, config, 4)) return -1;
  uint8_t back[4];
  if (t->read(t->ctx, t->addr, TMAG_DEVICE_CONFIG_1, back, 4)) return -1;
  return memcmp(back, config, 4) ? -2 : 0;
}

int hi_tmag_read(hi_tmag *t, float b[3]) {
  uint8_t d[6];
  if (t->read(t->ctx, t->addr, TMAG_X_MSB_RESULT, d, 6)) return -1;
  for (int i = 0; i < 3; ++i) b[i] = (int16_t)(d[2 * i] << 8 | d[2 * i + 1]) * t->mt_per_lsb;
  return 0;
}

/* ---- Elbow angle -> hand closure --------------------------------------------- */
void hi_hall_default_params(hi_hall_params *p) {
  p->b_open = p->b_closed = 0; /* not calibrated */
  p->tau = 0.03f;
  p->gamma = 1;
  p->dead = 0.05f;
}

int hi_hall_calibrated(const hi_hall_params *p) {
  return p->b_open > 0 && p->b_closed > 0 && fabsf(p->b_closed - p->b_open) >= 1e-3f;
}

void hi_hall_reset(hi_hall *h) { memset(h, 0, sizeof *h); h->closure = -1; }

float hi_hall_step(hi_hall *h, const hi_hall_params *p, const float b[3], float dt) {
  const float mag = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  h->b = h->init ? lowpass(h->b, mag, p->tau, dt) : mag;
  h->init = 1;
  if (!hi_hall_calibrated(p)) return h->closure = -1;
  const float span = p->b_closed - p->b_open; /* either sign: the field may also shrink */
  const float dead = clampf(p->dead, 0, 0.45f);
  float x = ((h->b - p->b_open) / span - dead) / (1 - 2 * dead);
  x = clampf(x, 0, 1);
  if (p->gamma > 0 && p->gamma != 1) x = powf(x, p->gamma);
  return h->closure = x;
}

/* ---- EMG clench detector ----------------------------------------------------- */
void hi_emg_default_params(hi_emg_params *p) {
  memset(p, 0, sizeof *p); /* clench = relax = 0: not calibrated */
  p->env_tau = 0.05f;
  p->hold = 0.03f;
  p->refractory = 0.8f;
}

int hi_emg_calibrated(const hi_emg_params *p) { return p->clench > p->relax; }

void hi_emg_reset(hi_emg *e) {
  e->armed = 0;
  e->above = 0;
  e->since_fire = 1e9f; /* no clench yet */
}

int hi_emg_step(hi_emg *e, const hi_emg_params *p, float x, float dt) {
  e->s = e->init ? lowpass(e->s, x, p->env_tau, dt) : x;
  e->init = 1;
  e->since_fire += dt;
  e->above = e->s > p->clench ? e->above + dt : 0;
  if (!hi_emg_calibrated(p)) e->armed = 0;
  else if (e->s < p->relax) e->armed = 1;
  if (!e->armed || e->above < p->hold || e->since_fire < p->refractory) return 0;
  e->armed = 0;
  e->since_fire = 0;
  return 1;
}
