/* Inputs for the hand's other control modes (env del2, README section 9): the
 * elbow's 3D hall sensor and an EMG clench detector. Plain C11, no platform
 * code, no heap, like lib/handctl and lib/kws: it runs the same on the Teensy,
 * in the host test (test/del2sim) and on bare metal. The firmware does the
 * I/O (two I2C transfer callbacks, ADC samples) and passes the numbers in.
 *
 * Hall: a magnet in the upper arm, a TMAG5273 on the forearm. Bending the
 * elbow brings them together and the field grows (not linearly). The
 * magnitude |B| is used, so the sensor's orientation doesn't matter. Two
 * calibration points (elbow straight, elbow fully bent) map it to a closure
 * 0..1; gamma bends that curve if the hand should respond more at one end.
 *
 * EMG: the module's output, sampled by the ADC. It rests well above 0 and
 * rises with muscle activity. Only a clench is detected, as a button: the
 * level (the reading low-passed, nothing else: in the reading's units) goes
 * above an upper line and stays there a short time. Each clench is one event;
 * the next one counts only after the level dropped below a lower line. The two
 * lines are set by hand on the signal's graph. The firmware toggles the hand
 * open/closed on each clench. */
#ifndef HANDIN_H
#define HANDIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- TMAG5273 (TI 3D linear hall sensor), register level --------------------
 * Registers per the TMAG5273 datasheet (SLYS048). Not yet run on hardware. */
#define HI_TMAG_ADDR 0x35 /* factory address of the A1/A2 parts (B 0x22, C 0x78, D 0x44) */

typedef struct {
  /* I2C: write n bytes from register reg on; read n bytes from register reg on
   * (the device auto-increments). Return 0 on success. */
  int (*write)(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, int n);
  int (*read)(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, int n);
  void *ctx;
  uint8_t addr;
  float mt_per_lsb; /* set by hi_tmag_init from the part's range */
  int version;      /* DEVICE_ID: 1 = x1 (+-40/80 mT), 2 = x2 (+-133/266 mT) */
} hi_tmag;

/* Checks the manufacturer ID and starts continuous X, Y, Z conversions on the
 * wider range. 0 ok, -1 no answer, -2 something else answered. */
int hi_tmag_init(hi_tmag *t);
/* The latest field in mT. 0 ok, -1 no answer. */
int hi_tmag_read(hi_tmag *t, float b[3]);

/* ---- Elbow angle -> hand closure ------------------------------------------- */
typedef struct {
  float b_open, b_closed; /* |B|, mT, elbow straight / fully bent; 0 = not set (a magnitude never is) */
  float tau;              /* low-pass time constant, s */
  float gamma;            /* closure = x^gamma of the linear fraction x: 1 linear */
  float dead;             /* this fraction at each end reads as fully open / fully closed */
} hi_hall_params;

typedef struct {
  float b;       /* filtered |B|, mT */
  float closure; /* 0 open .. 1 closed; -1 not calibrated */
  int init;
} hi_hall;

void hi_hall_default_params(hi_hall_params *p);
int hi_hall_calibrated(const hi_hall_params *p); /* both points set, and apart */
void hi_hall_reset(hi_hall *h);
/* One reading (mT, any axes order); returns the closure, or -1 if not calibrated. */
float hi_hall_step(hi_hall *h, const hi_hall_params *p, const float b[3], float dt);

/* ---- EMG clench detector --------------------------------------------------- */
/* Saved by the firmware as these 10 floats in this order: env_tau, hold and
 * refractory are where the earlier (adaptive) detector had them; the unused
 * ones were its other settings. */
typedef struct {
  float unused0;
  float env_tau;    /* s: low-pass of the reading: the level */
  float unused1, unused2;
  float clench;     /* input units (e.g. ADC counts): a clench is the level above this... */
  float relax;      /* ...after it was below this; not calibrated unless clench > relax */
  float hold;       /* s: ...for this long... */
  float unused3;
  float refractory; /* s: ...and not this soon after the last clench */
  float unused4;
} hi_emg_params;

typedef struct {           /* start from a zeroed one */
  float s;                 /* the level, input units */
  float above, since_fire; /* s */
  int armed, init;         /* init: s holds a level */
} hi_emg;

void hi_emg_default_params(hi_emg_params *p); /* not calibrated */
int hi_emg_calibrated(const hi_emg_params *p);
/* Starts the detection over, keeping the level: nothing fires until the level
 * was below relax once (a reset while clenched isn't a clench). */
void hi_emg_reset(hi_emg *e);
/* One sample; returns 1 once per clench. */
int hi_emg_step(hi_emg *e, const hi_emg_params *p, float x, float dt);

#ifdef __cplusplus
}
#endif
#endif
