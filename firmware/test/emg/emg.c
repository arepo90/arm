/* Host test of lib/handin's EMG clench detector (hi_emg) on a simulated module output, stepped at
 * 500 Hz as the firmware does. Prints PASS/FAIL per check; exits 1 on a failure.
 *
 * The signal rests at 1800 counts (+-15 at 37 Hz) and a clench lifts it by 800, as in test/main's
 * rig. The lines: relax 1900, clench 2200; the rest the defaults (low-pass 50 ms, hold 30 ms,
 * refractory 800 ms). The rule checked (handin.h): a clench is the level above the clench line for
 * the hold time, after it was below the relax line, and not within the refractory time of the last
 * one; nothing fires while not calibrated (clench <= relax) or after a reset until the level was
 * below the relax line. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "handin.h"

#define DT 0.002f

static hi_emg_params p;
static hi_emg e;
static double t;           /* s */
static double above_since; /* the level above the clench line since then; -1 below it */
static double held;        /* at the last clench: how long the level had been above the line */
static double fired_at, gap; /* the last clench's time; the time since the one before */
static int failed;

static void check(int ok, const char *what) {
  printf("%s %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) failed = 1;
}

/* d seconds of the signal lifted by lift; returns the clenches. */
static int run(double d, double lift) {
  int n = 0;
  for (const double end = t + d - DT / 2; t < end; t += DT) {
    const float x = (float)(1800 + 15 * sin(2 * M_PI * 37 * t) + lift);
    const int fired = hi_emg_step(&e, &p, x, DT);
    if (e.s <= p.clench) above_since = -1;
    else if (above_since < 0) above_since = t;
    if (fired) {
      held = t - above_since + DT;  /* the samples above, this one included */
      gap = t - fired_at;
      fired_at = t;
      ++n;
    }
  }
  return n;
}
#define REST(d) run(d, 0)
#define CLENCH(d) run(d, 800)

int main(void) {
  hi_emg_default_params(&p);
  check(!hi_emg_calibrated(&p), "the defaults are not calibrated");
  memset(&e, 0, sizeof e);
  hi_emg_reset(&e);
  above_since = -1;
  run(DT, 0);
  check(e.s == (float)(1800 + 15 * sin(0)), "the first reading is the level");
  check(REST(1) == 0 && fabsf(e.s - 1800) < 3, "the level is the low-passed reading: 1800 at rest");
  check(CLENCH(0.5) == 0 && e.s > 2500, "not calibrated: a clench doesn't fire (the level still follows)");
  p.relax = 1900;
  p.clench = 1900;
  check(!hi_emg_calibrated(&p), "clench = relax is not calibrated");
  p.clench = 2200;
  check(hi_emg_calibrated(&p), "clench above relax is calibrated");

  hi_emg_reset(&e);
  check(CLENCH(1) == 0, "after a reset while clenched: nothing (not below relax yet)");
  check(REST(1) == 0 && CLENCH(3) == 1, "relaxed, then clenched 3 s: one clench");
  check(held >= p.hold - DT / 2 && held <= p.hold + DT, "it fires once the level was above the line for the hold time");
  check(run(1, 200) == 0 && CLENCH(1) == 0, "down to 2000 (between the lines) and up again: none (not re-armed)");
  check(REST(1) == 0 && CLENCH(0.5) == 1, "below relax, then clenched: one");
  check(REST(1) == 0 && run(0.04, 800) == 0 && REST(1) == 0, "a 40 ms spike (above the line ~10 ms): none");

  check(CLENCH(0.25) == 1 && REST(0.2) == 0 && CLENCH(0.25) == 0,
        "a second clench within the refractory time (0.8 s): none");
  check(REST(1) == 0 && CLENCH(0.25) == 1 && REST(0.2) == 0 && CLENCH(1) == 1 && fabs(gap - p.refractory) < 2 * DT,
        "one still held when the refractory time ends fires then");

  check(REST(1) == 0 && CLENCH(0.2) == 1, "clenched");
  hi_emg_reset(&e);
  check(CLENCH(2) == 0, "a reset while clenched (emg on, new lines): none while held");
  check(REST(0.5) == 0 && CLENCH(0.5) == 1, "relaxed, clenched again: one");

  memset(&e, 0, sizeof e);  /* power-up while clenched */
  hi_emg_reset(&e);
  check(CLENCH(1) == 0 && REST(1) == 0 && CLENCH(0.5) == 1, "power-up while clenched: none until relaxed once");

  p.clench = p.relax = 0;
  hi_emg_reset(&e);
  check(REST(1) == 0 && CLENCH(1) == 0, "not calibrated again: none");
  if (failed) return 1;
  printf("ok: EMG detector\n");
  return 0;
}
