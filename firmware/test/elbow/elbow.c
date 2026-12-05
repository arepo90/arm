/* Host test of lib/handctl's elbow mode (hc_elbow): one finger on a simulated tendon plant, stepped
 * at 500 Hz as the firmware does, with the elbow's closure given every 10 ms. Prints PASS/FAIL per
 * check and the events of each case; exits 1 on a failure.
 *
 * The plant is test/main/rig.c's: motor 0.94 N*m/A, 1.87 ohm, 1.25 V*s/rad at 8.2 V, inertia 0.012,
 * viscous 0.05, static friction, opening springs 0.1 + 0.3 theta N*m, stops at 0 and 123 deg; plus
 * an object at obj_at: a spring of obj_k N*m/rad with a little damping, that only pushes. The servo
 * reports the position in encoder counts and the supply current of the last cycle's duty (register
 * 69: duty x motor current while driving, 0 back-driven, 6.5 mA steps). The parameters are the
 * user's hand's; the spring table is measured with hc_cal on the empty plant first, as homeall does.
 * For the cases about friction (`hand`), the plant takes the hand's M1 instead: its saved spring
 * table (2026-11-26) read as springs (close + open) / 2 and Coulomb friction (close - open) / 2, up
 * to 0.31 N*m (the test plant's: 0.03), with its own table measured the same way.
 *
 * The law checked (handctl.h, hc_elbow): before contact the finger tracks closure x theta_max; on
 * contact it grips, and the grip follows the bend: grip + clamp((closure - bend_at) /
 * max(1 - bend_at, 0.25), 0, 1) x (grip_max - grip), bend_at = the arm's closure at the contact (a bend
 * done before the finger got there asks nothing more; since 2026-11-30, before: the finger's contact
 * / theta_max, with 0.02), the closure followed with a 1 % backlash; it lets go once below
 * elbow_at - 0.05 (elbow_at = contact / theta_max), or at closure 0. A LOST (the object gave way 10 deg, or went) only reports: the
 * grip goes on, the target or the grip wall stops the finger, until the arm straightens. A grab
 * finds contact the same way; grabbing again while gripping asks grip_max. The elbow taking over a
 * grab's grip counts the bend from there. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "handctl.h"

#define DEG 0.017453293
#define DT 0.002
#define VOLTS 8.2
#define COUNT (2 * M_PI / 4096)
#define TMAX (120 * DEG)
#define STOP (123 * DEG)
#define RIGID 400.0
#define SOFT 1.5
#define OBJ (50 * DEG)
#define SPAN 0.25    /* the law's ELBOW_MIN_SPAN */
#define STEP 0.01    /* the law's ELBOW_STEP */
#define LET_GO 0.05  /* HC_ELBOW_LET_GO */
#define FRICTION 0.04 /* grip force vs the law: the spring table's friction side and the plant's static friction, N*m */

static hc_params P;
static hc_axis ax, calibrated, calibrated_hand;
static int hand; /* the plant has the hand's M1 springs and friction */
static double stick; /* hand: past 60 % of the stroke friction rises by this much as the finger slows (Stribeck): it sticks and slips */
static double th, w, duty, t;  /* plant: angle, speed; the duty last written */
static double obj_at, obj_k;    /* the object; obj_k 0 = none */
static double closure, noise;   /* the elbow; noise: +- this on every reading */
static int driving;             /* hc_elbow is called every 10 ms */
static long cycles;
static int fails;

/* What happened since clear(). */
static unsigned seen;
static int contacts, let_gos, changes, refused;
static double contact_th, contact_cl, contact_f, let_go_cl, let_go_t;
static double ref_v_max, ref_v_min, w_max, lag_max; /* while tracking */
static double dev_max;                              /* while tracking: |theta - closure x theta_max| */
static double dtau_max;                             /* gripping: the largest change of the grip in one cycle */
static double f_sum;                                /* the object's force, summed every cycle */
static int f_n, flips;                              /* flips: the grip's direction (its friction curve) changed */
static hc_mode last_mode;
static int last_dir;

static void check(int ok, const char *fmt, ...) {
  va_list v;
  va_start(v, fmt);
  printf("  %s ", ok ? "PASS" : "FAIL");
  vprintf(fmt, v);
  putchar('\n');
  va_end(v);
  fails += !ok;
}

static double force(void) { return obj_k > 0 && th > obj_at ? obj_k * (th - obj_at) : 0; }

/* The hand's M1, 2026-11-26 (mN*m over the stroke, here TMAX). */
static const double M1_CLOSE[16] = {116, 164, 214, 249, 295, 348, 381, 463, 517, 571, 625, 679, 696, 712, 728, 745};
static const double M1_OPEN[16] = {-26, -30, -20, -13, -10, -9, -5, 0, 7, 21, 35, 47, 65, 86, 117, 127};
static double m1(const double *v, double x) {
  const double f = fmin(fmax(x / TMAX * 15, 0), 15);
  const int i = f < 15 ? (int)f : 14;
  return (v[i] + (f - i) * (v[i + 1] - v[i])) / 1000;
}

static void plant(void) {
  const double h = DT / 20;
  for (int n = 0; n < 20; ++n) {
    const double motor = 0.94 * (VOLTS * duty - 1.25 * w) / 1.87;
    const double obj = force() > 0 ? fmax(force() + 0.3 * w, 0) : 0;
    double net;
    if (hand) { /* Coulomb friction; sticking takes a little more than sliding */
      const double drive = motor - 0.5 * (m1(M1_CLOSE, th) + m1(M1_OPEN, th)) - 0.05 * w - obj;
      const double f = fmax(0.5 * (m1(M1_CLOSE, th) - m1(M1_OPEN, th)), 0.03) +
                       (th > 0.6 * TMAX ? stick * exp(-fabs(w) / (3 * DEG)) : 0);
      if (w == 0 && fabs(drive) <= f + 0.03) continue;
      net = drive - f * (w > 0 || (w == 0 && drive > 0) ? 1 : -1);
      const double w1 = w + net / 0.012 * h;
      w = w * w1 < 0 ? 0 : w1;
      th += w * h;
      if (th < 0) th = 0, w = fmax(w, 0);
      if (th > STOP) th = STOP, w = fmin(w, 0);
      continue;
    }
    net = motor - (0.1 + 0.3 * th) - 0.05 * w - obj;
    if (fabs(w) < 1e-3 && fabs(net) < 0.03) net = 0, w = 0; /* static friction */
    w += net / 0.012 * h;
    th += w * h;
    if (th < 0) th = 0, w = fmax(w, 0);
    if (th > STOP) th = STOP, w = fmin(w, 0);
  }
}

static void note(unsigned e) {
  static const char *const names[] = {"HOMED", "CONTACT", "NO_CONTACT", "LOST", "SLIP", "OPENED",
                                      "CAL_DONE", "CAL_FAILED", "RUNAWAY", "STOP", "NO_STOP", "LET_GO"};
  printf("    %6.3f s", t);
  for (int i = 0; i < 12; ++i) {
    if (e & 1u << i) printf(" %s", names[i]);
  }
  printf(": theta %.1f deg, closure %.3f, force %.2f N*m", th / DEG, closure, force());
  if (e & HC_EV_CONTACT) {
    ++contacts;
    contact_th = th;
    contact_cl = ax.elbow_now;
    contact_f = force();
    printf(" (%s)", ax.stall_t >= P.stall_time                 ? "stall"
                    : ax.ref - ax.theta > P.contact_err ? "ramp ahead"
                                                        : "behind");
  }
  if (e & HC_EV_LET_GO) {
    ++let_gos;
    let_go_cl = closure;
    let_go_t = t;
  }
  putchar('\n');
  seen |= e;
}

static void clear(void) {
  seen = 0;
  contacts = let_gos = changes = refused = flips = 0;
  ref_v_max = ref_v_min = w_max = lag_max = dev_max = dtau_max = 0;
  last_mode = ax.mode;
  last_dir = ax.grip_dir;
}

/* One control cycle: the plant moves under the last duty, then the servo is read and driven. */
static void step(void) {
  if (driving && cycles % 5 == 0) {
    const double c = closure + noise * (2.0 * rand() / RAND_MAX - 1);
    if (hc_elbow(&ax, &P, (float)c)) ++refused;
  }
  plant();
  const double i = (VOLTS * duty - 1.25 * w) / 1.87;
  const double supply = duty * i > 0 ? round(duty * i / 0.0065) * 0.0065 : 0;
  const hc_mode was = ax.mode;
  const double grip_was = ax.tau_cmd;
  duty = hc_step(&ax, &P, (float)(round(th / COUNT) * COUNT), (float)supply, HC_I_SUPPLY, VOLTS, DT);
  duty = round(duty * 1000) / 1000;
  const unsigned e = hc_take_events(&ax);
  if (e) note(e);
  if (ax.mode == HC_TRACK) {
    ref_v_max = fmax(ref_v_max, ax.ref_v);
    ref_v_min = fmin(ref_v_min, ax.ref_v);
    w_max = fmax(w_max, w);
    lag_max = fmax(lag_max, fabs(ax.theta - ax.ref));
    dev_max = fmax(dev_max, fabs(th - closure * TMAX));
  }
  if (was == HC_GRIP && ax.mode == HC_GRIP) dtau_max = fmax(dtau_max, fabs(ax.tau_cmd - grip_was));
  if (ax.mode != last_mode) ++changes, last_mode = ax.mode;
  if (ax.mode == HC_GRIP && ax.grip_dir != last_dir) ++flips;
  last_dir = ax.grip_dir;
  f_sum += force();
  ++f_n;
  ++cycles;
  t += DT;
}

static void run(double secs) {
  for (long n = lround(secs / DT); n > 0; --n) step();
}

/* The arm moves linearly to closure `to` in secs. */
static void bend(double to, double secs) {
  const double from = closure;
  const long n = lround(secs / DT);
  for (long k = 1; k <= n; ++k) {
    closure = from + (to - from) * k / n;
    step();
  }
}

/* As bend(), stopping once the target reaches ref (rad). */
static void bend_until(double to, double secs, double ref) {
  const double from = closure;
  const long n = lround(secs / DT);
  for (long k = 1; k <= n && ax.ref < ref; ++k) {
    closure = from + (to - from) * k / n;
    step();
  }
}

/* The calibrated finger, open and holding, with this object; the elbow straight. */
static void start(int table, double at, double k) {
  th = w = duty = t = 0;
  obj_at = at;
  obj_k = k;
  closure = noise = 0;
  driving = 1;
  ax = hand ? calibrated_hand : calibrated;
  if (!table) ax.table.span = 0;
  hc_activate(&ax, 0);
  run(0.2);
  clear();
}

/* The law: the grip with the arm at closure c, for the present contact. */
static double expected(double c) {
  const double bend = fmin(fmax((c - ax.bend_at) / fmax(1 - ax.bend_at, SPAN), 0), 1);
  return P.grip + bend * fmax(P.grip_max - P.grip, 0);
}

/* The object's force averaged since the last call (a rigid object rings at ~30 Hz). */
static double mean_force(void) {
  const double f = f_n ? f_sum / f_n : force();
  f_sum = f_n = 0;
  return f;
}

/* The force after settling: the mean over 0.2 s. */
static double settled_force(void) {
  mean_force();
  run(0.2);
  return mean_force();
}

/* Bends to `to` in steps of 0.05 s; returns the largest difference between the object's force (mean
 * over each step) and the law at the closure reached. */
static double bend_following(double to, double secs) {
  const int n = (int)lround(secs / 0.05);
  const double from = closure;
  double worst = 0;
  mean_force();
  for (int k = 1; k <= n; ++k) {
    bend(from + (to - from) * k / n, 0.05);
    worst = fmax(worst, fabs(mean_force() - expected(closure)));
  }
  return worst;
}

/* The grip allows for the 1 % backlash on the closure (the law's slope x 1 %) and friction. */
static double grip_tolerance(void) { return STEP * (P.grip_max - P.grip) / fmax(1 - ax.bend_at, SPAN) + FRICTION; }

static int moving_events(void) { return seen & (HC_EV_CONTACT | HC_EV_LOST | HC_EV_LET_GO | HC_EV_RUNAWAY); }

static void law(void) {
  puts("0) hc_elbow_grip is the law");
  double worst = 0;
  const double ats[] = {0.017, 0.42, 0.75, 0.9, 1.0};
  for (int i = 0; i < 5; ++i) {
    ax.bend_at = (float)ats[i];
    for (int k = 0; k <= 100; ++k) worst = fmax(worst, fabs(hc_elbow_grip(&ax, &P, k / 100.0f) - expected(k / 100.0)));
  }
  check(worst < 1e-5, "contacts with the arm at 1.7..100 %%, closure 0..1: largest difference %.1e N*m", worst);
}

static void slow_free(double secs) {
  start(1, 0, 0);
  bend(1, secs);
  run(1);
  const double up = dev_max;
  bend(0, secs);
  run(1);
  check(!moving_events() && up < 5 * DEG && dev_max < 5 * DEG && th < 2 * DEG,
        "bend over %.0f s (%.1f deg/s) and back: no contact or let go; finger within %.1f / %.1f deg; ends at %.1f deg",
        secs, TMAX / secs / DEG, up / DEG, dev_max / DEG, th / DEG);
}

static void free_air(void) {
  puts("a) no object");
  slow_free(8);
  slow_free(12);
  slow_free(30);

  start(1, 0, 0);
  bend(1, 0.5); /* fast: in 0.5 s */
  run(4);
  check(ref_v_max <= P.approach_speed * 1.001, "fast bend: target closes at most %.1f deg/s (approach_speed %.0f)",
        ref_v_max / DEG, P.approach_speed / DEG);
  check(w_max <= P.approach_speed * 1.25, "fast bend: finger closes at most %.1f deg/s", w_max / DEG);
  check(lag_max < 5 * DEG, "fast bend: finger within %.1f deg of the target (< 5)", lag_max / DEG);
  check(fabs(th - TMAX) < 2 * DEG, "fast bend: ends at %.1f deg", th / DEG);
  bend(0, 0.5);
  run(2);
  check(ref_v_min < -0.95 * P.track_speed && ref_v_min >= -P.track_speed * 1.001,
        "fast straightening: target opens at %.1f deg/s (track_speed %.0f)", -ref_v_min / DEG, P.track_speed / DEG);
  check(th < 2 * DEG, "fast straightening: ends at %.1f deg", th / DEG);
  check(!moving_events() && refused == 0, "fast: no contact, lost, let go or runaway; nothing refused");

  start(1, 0, 0);
  bend(0.1, 2);    /* 6 deg/s */
  bend(0.4, 1);    /* 36 */
  bend(0.45, 1.5); /* 4 */
  bend(0.75, 0.5); /* 72: the target at 35 */
  run(0.5);
  bend(0.8, 0.3); /* 20 */
  bend(1, 0.6);   /* 40 */
  run(1);
  check(!moving_events(), "arm speed changing mid-bend (6, 36, 4, 72, rest, 20, 40 deg/s): no contact");

  start(1, 0, 0);
  for (int k = 0; k < 20; ++k) { /* start-stop: 5 % in 0.1 s, then 0.3 s still */
    bend(closure + 0.05, 0.1);
    run(0.3);
  }
  check(!moving_events() && fabs(th - TMAX) < 2 * DEG, "start-stop bend (20 x 5 %%): no contact, ends at %.1f deg",
        th / DEG);

  start(1, 0, 0);
  bend(0.3, 3);
  run(1);
  clear();
  bend(1, 1);
  run(1);
  check(!moving_events(), "from rest at closure 0.3, fast to 1: no contact from the break-away");
}

/* Rigid object: contact, the grip follows the law with the bend, holds within 5 % of straightening,
 * lets go once past that, and the finger opens with the arm. */
static void rigid(double *at47, double *at1) {
  puts("b) rigid object at 50 deg");
  start(1, OBJ, RIGID);
  bend(0.47, 2); /* 28 deg/s */
  run(1);
  check(contacts == 1 && fabs(contact_th - OBJ) < 3 * DEG && ax.bend_at == (float)contact_cl,
        "contact at %.1f deg (object at 50), closure %.3f: the grip's bend_at", contact_th / DEG, contact_cl);
  *at47 = settled_force();
  check(fabs(*at47 - expected(closure)) < grip_tolerance(), "closure 0.47: force %.3f N*m (law %.3f, +- %.3f)", *at47,
        expected(closure), grip_tolerance());
  const double worst = bend_following(1, 3);
  check(worst < grip_tolerance(), "bending to 1 in 3 s: force (50 ms means) within %.3f N*m of the law (+- %.3f)",
        worst, grip_tolerance());
  run(1);
  *at1 = settled_force();
  check(fabs(*at1 - P.grip_max) < FRICTION, "fully bent: force %.3f N*m (grip_max %.2f)", *at1, P.grip_max);
  check(!(seen & (HC_EV_LOST | HC_EV_LET_GO)) && ax.mode == HC_GRIP, "gripped throughout");

  const double at = ax.elbow_at;
  clear();
  bend(at - 0.03, 1.5);
  run(0.5);
  const double held = settled_force();
  check(ax.mode == HC_GRIP && !seen, "straightened to %.3f (contact at %.3f): still gripping, force %.3f", closure,
        at, held);
  bend(0, 3); /* 0.13 per s: through the let-go point slowly */
  run(1);
  double after = 0; /* the finger vs the arm from 0.3 s after letting go */
  check(let_gos == 1 && let_go_cl < at - LET_GO && let_go_cl > at - LET_GO - 0.01 && contacts == 0,
        "straightening to 0: %d let go (one) at closure %.3f (contact %.3f - %.2f), %d contacts", let_gos, let_go_cl,
        at, LET_GO, contacts);
  start(1, OBJ, RIGID); /* again, watching the finger after the let go */
  bend(at + 0.1, 2);
  run(1);
  bend(at - 0.03, 1);
  clear();
  for (long n = lround(3 / DT); n > 0; --n) {
    closure -= (at - 0.03) / lround(3 / DT);
    step();
    if (let_gos && t - let_go_t > 0.3) after = fmax(after, fabs(th - closure * TMAX));
  }
  run(1);
  check(let_gos == 1 && contacts == 0 && after < 3 * DEG && th < 2 * DEG && force() == 0,
        "the finger opens with the arm: within %.1f deg of closure x theta_max, ends at %.1f deg", after / DEG,
        th / DEG);

  puts("b2) rigid object, straightening fast from full bend");
  start(1, OBJ, RIGID);
  bend(1, 3);
  run(1);
  clear();
  bend(0, 0.6);
  run(1.5);
  check(let_gos == 1 && contacts == 0 && th < 3 * DEG, "%d let go, %d contacts after, ends at %.1f deg", let_gos,
        contacts, th / DEG);

  puts("b3) rigid object, the arm straight at once (closure 0.6 -> 0)");
  start(1, OBJ, RIGID);
  bend(0.6, 2.5);
  run(1);
  clear();
  closure = 0;
  run(2);
  check(let_gos == 1 && contacts == 0 && ax.mode == HC_TRACK && th < 2 * DEG, "%d let go, %d contacts, ends at %.1f deg",
        let_gos, contacts, th / DEG);

  puts("b4) the arm held at the let-go point, closure noise +-1 %");
  start(1, OBJ, RIGID);
  bend(0.6, 2.5);
  run(1);
  const double at4 = ax.elbow_at;
  clear();
  bend(at4 - LET_GO, 1);
  noise = 0.01;
  run(3);
  noise = 0;
  bend(at4 - 0.02, 0.5); /* back up, still short of the object */
  run(1);
  check(let_gos == 1 && contacts == 0 && ax.mode == HC_TRACK, "%d let go, %d contacts (no re-grip), mode %s",
        let_gos, contacts, hc_mode_name(ax.mode));

  puts("f) re-contact after letting go");
  start(1, OBJ, RIGID);
  bend(0.47, 2);
  bend(0, 1.5);
  run(1);
  printf("    let go %s, at %.1f deg\n", seen & HC_EV_LET_GO ? "yes" : "no", th / DEG);
  clear();
  bend(0.6, 3);
  run(0.5);
  check(contacts == 1 && fabs(contact_th - OBJ) < 3 * DEG && ax.mode == HC_GRIP, "contact at %.1f deg, gripping",
        contact_th / DEG);
}

/* The same closure reached fast or slowly: a bend done before the finger got there asks nothing more
 * (the arm usually bends faster than the finger closes, approach_speed): fast, the grip stays grip;
 * in step with the finger, it grows with the bend past the contact. Always the law. */
static void same_closure(void) {
  puts("j) closure 0.7 by a fast and a slow bend, rigid object at 50 deg");
  const double secs[] = {0.7, 2, 8};
  double g[3], off = 0, tol = 0;
  for (int i = 0; i < 3; ++i) {
    start(1, OBJ, RIGID);
    bend(0.7, secs[i]);
    run(1.5);
    const double f = settled_force();
    g[i] = ax.tau_cmd;
    printf("    in %.1f s: contact at %.1f deg with the arm at %.3f, grip %.3f, force %.3f N*m (law %.3f)\n", secs[i],
           contact_th / DEG, contact_cl, ax.tau_cmd, f, expected(0.7));
    off = fmax(off, fabs(f - expected(0.7)));
    tol = fmax(tol, grip_tolerance());
  }
  check(fabs(g[0] - P.grip) < 1e-4 && g[2] > g[0] + 0.15,
        "fast: the arm at 0.7 before the contact, the grip stays %.3f (grip %.2f); slow: %.3f", g[0], P.grip, g[2]);
  check(off < tol, "the forces within %.3f of the law (+- %.3f)", off, tol);
}

static void near_closed(void) {
  puts("k) rigid object at 108 deg (90 % of the stroke)");
  start(1, 108 * DEG, RIGID);
  bend(1, 4);
  run(1.5);
  const double f = settled_force(), law1 = expected(1);
  check(contacts == 1 && fabs(contact_th - 108 * DEG) < 3 * DEG, "contact at %.1f deg, the arm at %.3f",
        contact_th / DEG, ax.bend_at);
  check(law1 < P.grip_max - 0.1 && fabs(f - law1) < FRICTION,
        "fully bent: force %.3f N*m, the law %.3f: %.0f %% of the bend left, less than %.0f %%: not grip_max %.2f", f,
        law1, 100 * (1 - ax.bend_at), 100 * SPAN, P.grip_max);
}

static void at_start(void) {
  puts("l) rigid object at 2 deg (the start of the stroke)");
  start(1, 2 * DEG, RIGID);
  bend(0.5, 2);
  run(1);
  check(contacts == 1 && contact_th < 4 * DEG && ax.mode == HC_GRIP, "contact at %.1f deg, elbow_at %.3f",
        contact_th / DEG, ax.elbow_at);
  bend(0.01, 2);
  run(0.5);
  const double held = settled_force();
  check(ax.mode == HC_GRIP && let_gos == 0, "straightened to closure 0.01: still gripping, force %.3f", held);
  clear();
  closure = 0;
  run(1.5);
  check(let_gos == 1 && contacts == 0 && ax.mode == HC_TRACK && th < 1 * DEG,
        "closure 0: %d let go, %d contacts, ends at %.1f deg", let_gos, contacts, th / DEG);
}

/* The most the object can feel when the target is found contact_err ahead of a finger it stopped,
 * the target closing at speed: the impedance (stiffness, damping), the spring table's rise over that
 * distance, friction. */
static double detect_bound(double speed) {
  const double slope = (calibrated.table.close[HC_TABLE_N - 1] - calibrated.table.close[0]) / calibrated.table.span;
  return (P.imp_k + slope) * P.contact_err + P.imp_b * speed + FRICTION;
}

/* Slow bends onto a rigid object: the target closes slower than ELBOW_MOVING x approach_speed, so
 * only the target far ahead (contact_err) finds it. */
static void slow_onto(double secs) {
  start(1, OBJ, RIGID);
  bend(1, secs);
  run(1);
  const double bound = detect_bound(TMAX / secs), f = settled_force();
  check(contacts == 1 && fabs(contact_th - OBJ) < 2 * DEG && contact_f < bound && ax.mode == HC_GRIP &&
            fabs(f - P.grip_max) < FRICTION,
        "bend over %.0f s: contact at %.1f deg, force at detection %.3f N*m (< %.3f); fully bent %.3f (grip_max %.2f)",
        secs, contact_th / DEG, contact_f, bound, f, P.grip_max);
}

/* The finger at rest, the object `ahead` deg past it, then the arm bends fast. */
static void from_rest(double ahead) {
  start(1, 0.3 * TMAX + ahead * DEG, RIGID);
  bend(0.3, 3);
  run(1);
  check(contacts == 0, "%.0f deg ahead: at rest at %.1f deg, no contact", ahead, th / DEG);
  clear();
  bend(1, 1);
  run(1);
  const double bound = detect_bound(P.approach_speed);
  check(contacts == 1 && contact_th > obj_at - 0.5 * DEG && contact_th < obj_at + 2 * DEG && contact_f < bound,
        "%.0f deg ahead: one contact (%d) at %.1f deg (object at %.1f), force at detection %.3f N*m (< %.3f)", ahead,
        contacts, contact_th / DEG, obj_at / DEG, contact_f, bound);
}

static void slow_and_rest(void) {
  puts("m) slow bends onto a rigid object at 50 deg");
  slow_onto(12);
  slow_onto(30);
  puts("n) bending from rest with the object ahead");
  from_rest(2);
  from_rest(20);
}

static void soft(double rigid47, double rigid1) {
  puts("c) soft object at 50 deg");
  start(1, OBJ, SOFT);
  bend(0.47, 2);
  run(1);
  const double f47 = force();
  bend(1, 3);
  run(1);
  const double f1 = force();
  double lo = th, hi = th;
  for (int k = 0; k < 500; ++k) {
    step();
    lo = fmin(lo, th), hi = fmax(hi, th);
  }
  check(contacts >= 1 && f47 < rigid47 && f1 < rigid1,
        "force %.3f at 0.47, %.3f bent (rigid %.3f, %.3f); %d contacts", f47, f1, rigid47, rigid1, contacts);
  check(!(seen & HC_EV_RUNAWAY) && contacts <= 3 && changes <= 6, "sane: %d mode changes, mode %s at the end",
        changes, hc_mode_name(ax.mode));
  check(hi - lo < 1 * DEG, "still once bent: theta moves %.2f deg in 1 s", (hi - lo) / DEG);

  /* Softer: pushed past the LOST point (10 deg), the grip goes on; no new contact deeper in. */
  const double ks[] = {0.7, 0.3};
  for (int i = 0; i < 2; ++i) {
    start(1, OBJ, ks[i]);
    bend(1, 4);
    run(1);
    double flo = 1e9, fhi = 0;
    mean_force();
    for (int k = 0; k < 40; ++k) {
      run(0.05);
      const double f = mean_force();
      flo = fmin(flo, f), fhi = fmax(fhi, f);
    }
    check(contacts == 1 && ax.mode == HC_GRIP && th <= ax.wall + 2 * DEG && fhi - flo < 0.02,
          "k %.1f N*m/rad: %d contact, %s, %.1f deg into it (the wall %.1f), force %.3f..%.3f N*m", ks[i], contacts,
          hc_mode_name(ax.mode), (th - OBJ) / DEG, (ax.wall - OBJ) / DEG, flo, fhi);
  }

  /* A sponge (k 0.3), the arm fully bent in 1 s, long before the finger gets there: the grip stays
   * grip, as a grab's, not grip_max (2026-11-30; before, the finger went to the grip wall). */
  start(1, OBJ, 0.3);
  driving = 0;
  hc_grab(&ax, &P);
  run(6);
  const double grab_in = th - OBJ;
  start(1, OBJ, 0.3);
  bend(1, 1);
  run(5);
  check(contacts == 1 && ax.mode == HC_GRIP && fabs(ax.tau_cmd - P.grip) < 1e-4 && fabs(th - OBJ - grab_in) < 1 * DEG,
        "k 0.3, bent fully in 1 s: grip %.3f (grip %.2f), %.1f deg into it (a grab: %.1f; the wall %.1f)", ax.tau_cmd,
        P.grip, (th - OBJ) / DEG, grab_in / DEG, (ax.wall - OBJ) / DEG);
}

/* Removed: LOST, the grip goes on, the finger stops at its target or the grip wall; straightening
 * past the contact lets go, and the finger opens with the arm. */
static void removed(void) {
  puts("d) object removed while gripping");
  start(1, OBJ, RIGID);
  bend(0.7, 2.5);
  run(1);
  check(ax.mode == HC_GRIP, "gripping at closure 0.7, force %.3f", force());
  clear();
  obj_k = 0;
  run(3);
  const double stop = fmin(ax.ref, ax.wall);
  check((seen & HC_EV_LOST) && contacts == 0 && let_gos == 0 && ax.mode == HC_GRIP && fabs(th - stop) < 2 * DEG,
        "lost, still gripping (%s), no new contact (%d): the finger at %.1f deg, its target %.1f, the wall %.1f",
        hc_mode_name(ax.mode), contacts, th / DEG, ax.ref / DEG, ax.wall / DEG);
  bend(0.3, 1.5);
  run(1.5);
  check(let_gos == 1 && contacts == 0 && ax.mode == HC_TRACK && fabs(th - closure * TMAX) < 3 * DEG,
        "straightened to %.2f: %d let go, it opens with the arm (%s): %.1f deg, closure x max %.1f", closure, let_gos,
        hc_mode_name(ax.mode), th / DEG, closure * TMAX / DEG);
}

/* A spring table off by err N*m (the hand's M2 and M3 read 0.05-0.23 above theirs in free air,
 * 2026-11-25; a grab then found contact in the first 0.1 s): an empty hand closes fully, grabbed
 * or by the elbow. */
static void table_off(double err) {
  double end[2];
  int found[2];
  for (int how = 0; how < 2; ++how) {
    start(1, 0, 0);
    for (int i = 0; i < HC_TABLE_N; ++i) ax.table.close[i] += (float)err, ax.table.open[i] += (float)err;
    if (how == 0) {
      driving = 0;
      hc_grab(&ax, &P);
      run(6);
    } else {
      bend(1, 3);
      run(2);
    }
    end[how] = th, found[how] = contacts;
  }
  /* Tracking has no integral: a table too low leaves the finger err / imp_k short. */
  const double short_by = fmax(-err, 0) / P.imp_k;
  check(!found[0] && !found[1] && fabs(end[0] - TMAX) < 3 * DEG && fabs(end[1] - TMAX) < 3 * DEG + short_by,
        "table %+.2f N*m: a grab closes to %.1f deg, the elbow to %.1f (short by %.1f + 3), no contact (%d, %d)", err,
        end[0] / DEG, end[1] / DEG, short_by / DEG, found[0], found[1]);
}

/* A finger whose friction rises as it slows past 60 % of its stroke: the calibration records only
 * steady motion, and counts the points it measured (main.c says so when some are filled in). The
 * plant has no tendon stretch, so it doesn't stick while the motor pulls it closed (M1 did, at 0-3
 * then 24-34 deg/s, 2026-11-27); opening, against the springs, it loses one. */
static void sticking(void) {
  puts("s) calibrating a finger whose friction rises as it slows past 60 % of its stroke");
  hand = 1;
  stick = 0.2;
  hc_init(&ax);
  ax.theta_max = (float)TMAX;
  hc_set_zero(&ax, 0, 1);
  hc_activate(&ax, 0);
  th = w = duty = 0;
  clear();
  hc_cal(&ax, &P);
  for (int k = 0; k < 60000 && !(seen & (HC_EV_CAL_DONE | HC_EV_CAL_FAILED)); ++k) step();
  check((seen & HC_EV_CAL_DONE) && ax.cal_measured[0] == HC_TABLE_N && ax.cal_measured[1] < HC_TABLE_N,
        "measured %d of %d points closing, %d opening (the smooth fingers above: all of them)", ax.cal_measured[0],
        HC_TABLE_N, ax.cal_measured[1]);
  hand = 0;
  stick = 0;
}

/* A grab, then a grab again while gripping (voice "close" twice): grip, then grip_max. */
static void tighten(void) {
  puts("q) grabbing again while gripping");
  start(1, OBJ, RIGID);
  driving = 0;
  hc_grab(&ax, &P);
  run(3);
  const double f0 = settled_force();
  const char *why = hc_grab(&ax, &P);
  run(1.5);
  const double f1 = settled_force();
  check(!why && contacts == 1 && ax.mode == HC_GRIP && fabs(f0 - P.grip) < FRICTION && fabs(f1 - P.grip_max) < FRICTION,
        "rigid object: force %.3f N*m (grip %.2f), again %.3f (grip_max %.2f)", f0, P.grip, f1, P.grip_max);
}

/* The hand's friction: a grip found with more force than it asks (a fast grab: 50 deg/s), or
 * lowered by straightening, ends at the grip, not at what the friction holds. */
static void hand_friction(void) {
  puts("p) the hand's friction (M1)");
  hand = 1;
  const float speed = P.approach_speed;
  P.approach_speed = 50 * DEG;
  start(1, 80 * DEG, RIGID);
  driving = 0;
  hc_grab(&ax, &P);
  run(4);
  double f = settled_force();
  check(contacts == 1 && ax.mode == HC_GRIP && fabs(f - P.grip) < 0.06,
        "a grab at 50 deg/s onto a rigid object at 80 deg: contact at %.1f deg, force %.3f N*m (grip %.2f)",
        contact_th / DEG, f, P.grip);
  P.approach_speed = speed;
  start(1, 80 * DEG, RIGID);
  bend(1, 3);
  run(1);
  const double full = settled_force(), law1 = expected(1), at = ax.bend_at, c = at + 0.5 * (1 - at);
  bend(c, 1);
  run(1);
  f = settled_force();
  check(ax.mode == HC_GRIP && fabs(full - law1) < 0.06 && fabs(f - expected(ax.elbow_now)) < 0.06,
        "the elbow: fully bent %.3f N*m (the law %.3f), straightened half way to %.3f: %.3f (the law %.3f)", full,
        law1, closure, f, expected(ax.elbow_now));
  start(1, 0, 0);
  driving = 0;
  hc_grab(&ax, &P);
  run(8);
  check(contacts == 0 && fabs(th - TMAX) < 3 * DEG, "an empty hand grabbed: no contact, closes to %.1f deg", th / DEG);
  hand = 0;
}

/* A grab's grip, then the elbow at closure c: it counts the bend from there, so the grip stays the
 * grab's (before 2026-11-30 it went to the law of the contact point: grip_max at full bend). */
static void take_over(double c) {
  start(1, OBJ, RIGID);
  driving = 0;
  hc_grab(&ax, &P);
  run(3);
  const double f0 = settled_force(), g0 = ax.tau_cmd;
  check(contacts == 1 && ax.mode == HC_GRIP && fabs(f0 - P.grip) < FRICTION, "grab: contact at %.1f deg, force %.3f",
        contact_th / DEG, f0);
  closure = c;
  driving = 1;
  clear();
  run(1.5);
  const double f = settled_force();
  check(ax.mode == HC_GRIP && ax.elbow && !seen && fabs(ax.bend_at - c) < 1e-6 && fabs(ax.tau_cmd - g0) < 1e-4,
        "closure %.2f: adopted (bend_at %.3f), the grip stays %.3f N*m (was %.3f)", c, ax.bend_at, ax.tau_cmd, g0);
  check(fabs(f - P.grip) < FRICTION, "closure %.2f: force %.3f N*m (grip %.2f)", c, f, P.grip);
}

static void grab(void) {
  puts("e) a grab's grip taken over by the elbow");
  take_over(0.6);
  const double worst = bend_following(1, 2);
  run(1);
  const double f = settled_force();
  check(worst < grip_tolerance() && fabs(f - P.grip_max) < FRICTION,
        "then bending to 1 in 2 s: within %.3f N*m of the law (+- %.3f); fully bent %.3f (grip_max %.2f)", worst,
        grip_tolerance(), f, P.grip_max);
  take_over(1);
}

static void no_table(void) {
  puts("g) no spring table");
  start(0, OBJ, RIGID);
  bend(0.6, 2.5);
  run(1);
  check(contacts == 1 && fabs(contact_th - OBJ) < 3 * DEG && ax.stall_t >= P.stall_time,
        "contact at %.1f deg by a stall; force %.3f N*m after 1 s", contact_th / DEG, force());
}

/* hc_hold() (voice "stop") while the elbow tracks: the target stays, nothing found after. */
static void stopped(void) {
  puts("o) hc_hold while the elbow tracks");
  start(1, 0, 0);
  bend_until(1, 2, 40 * DEG);
  const double v = ax.ref_v;
  driving = 0;
  hc_hold(&ax);
  const double ref = ax.ref;
  clear();
  run(2);
  check(ax.mode == HC_TRACK && !ax.elbow && ax.ref == ref && ax.goal == ref && fabs(th - ref) < 2 * DEG && !seen,
        "free air, closing at %.1f deg/s: target frozen at %.1f deg, finger at %.1f, no events", v / DEG, ref / DEG,
        th / DEG);

  start(1, OBJ, RIGID);
  bend_until(1, 12, OBJ + 5 * DEG); /* pressing, 5 deg short of contact_err */
  driving = 0;
  hc_hold(&ax);
  const double ref2 = ax.ref;
  clear();
  const double f0 = settled_force();
  run(3);
  const double f1 = settled_force();
  check(ax.mode == HC_TRACK && ax.ref == ref2 && contacts == 0 && fabs(f1 - f0) < 0.01,
        "pressing on the object, the target %.1f deg: frozen, no contact in 3 s, force %.3f -> %.3f N*m", ref2 / DEG, f0,
        f1);
}

static void noisy(double n) {
  printf("h) closure noise +-%.1f %%\n", 100 * n);
  start(1, 0, 0);
  bend(0.5, 2);
  run(0.5);
  clear();
  noise = n;
  double lo = th, hi = th;
  for (int k = 0; k < 2500; ++k) {
    step();
    lo = fmin(lo, th), hi = fmax(hi, th);
  }
  check(!seen && changes == 0 && hi - lo < 2 * 2 * n * TMAX + 0.2 * DEG,
        "free air at 0.5: no events, no mode change; the finger follows the noise: %.2f deg (the noise %.2f; < 2 x "
        "+ 0.2)",
        (hi - lo) / DEG, 2 * n * TMAX / DEG);

  start(1, OBJ, RIGID);
  bend(48.0 / 120, 2);
  run(0.5);
  clear();
  noise = n;
  run(5);
  check(!seen && changes == 0 && ax.mode == HC_TRACK, "2 deg short of the object: no events, no mode change");

  /* Gripping, the arm still: at the bend the grip took, and a step off it (the backlash's edge). A step
   * off, the noise's peaks toward the edge move the bend once, at most the noise (the backlash), and
   * the grip with it; after that it holds still. (The force then may move more than the grip: the
   * plant's static friction, 0.03, can let go. Before 2026-11-30 the force had stuck above the grip
   * and stayed; checked: the same after 0.5 s, the grip's rise.) */
  for (int off = 0; off < 2; ++off) {
    start(1, OBJ, RIGID);
    bend(0.6, 2.5);
    run(1);
    closure = ax.elbow_now + STEP * off;
    run(0.5);
    const double f0 = settled_force(), g0 = ax.tau_cmd;
    clear();
    noise = n;
    run(0.5);
    const double f1 = settled_force(), rise = off * n * (P.grip_max - P.grip) / fmax(1 - ax.bend_at, SPAN);
    lo = hi = f1;
    for (int k = 0; k < 90; ++k) {
      run(0.05);
      const double f = mean_force();
      lo = fmin(lo, f), hi = fmax(hi, f);
    }
    check(!seen && changes == 0 && ax.mode == HC_GRIP && flips <= 5 && hi - lo < 0.02 && ax.tau_cmd - g0 <= rise + 1e-4,
          "gripping at %.3f (%s): the grip %.3f -> %.3f (at most %.3f more); from 0.5 s on the force %.3f..%.3f N*m in "
          "50 ms means (%.3f still); the grip changed direction %d times in 5 s",
          closure, off ? "a step off" : "at its bend", g0, ax.tau_cmd, rise, lo, hi, f0, flips);
  }
}

static void old_track(void) {
  puts("i) hc_track: no contact detection");
  start(1, OBJ, RIGID);
  bend(0.2, 1);
  driving = 0;
  clear();
  const char *why = hc_track(&ax, &P, (float)TMAX);
  run(3);
  check(!why && !ax.elbow && ax.mode == HC_TRACK && !(seen & HC_EV_CONTACT),
        "pressing on the object at %.1f deg: still tracking, no contact (force %.2f N*m)", th / DEG, force());
}

int main(void) {
  srand(1); /* the noise: the same every run */
  hc_default_params(&P);
  P.grip_imp = 1;
  P.tension = -0.15f;
  P.i_max = 2.0f;
  P.i_hard = 2.1f;
  P.imp_i_max = 0.2f;
  P.grip = 0.25f;
  P.grip_max = 0.8f;

  hc_init(&ax);
  ax.theta_max = (float)TMAX;
  hc_set_zero(&ax, 0, 1);
  hc_activate(&ax, 0);
  puts("calibration");
  hc_cal(&ax, &P);
  for (int k = 0; k < 30000 && !(seen & (HC_EV_CAL_DONE | HC_EV_CAL_FAILED)); ++k) step();
  run(1);
  const hc_table *tb = &ax.table;
  printf("    closing %.2f..%.2f, opening %.2f..%.2f N*m (springs 0.10..%.2f)\n", tb->close[0],
         tb->close[HC_TABLE_N - 1], tb->open[0], tb->open[HC_TABLE_N - 1], 0.1 + 0.3 * TMAX);
  check((seen & HC_EV_CAL_DONE) && tb->span > 0 && ax.cal_measured[0] == HC_TABLE_N && ax.cal_measured[1] == HC_TABLE_N,
        "spring table measured: %d and %d of %d points", ax.cal_measured[0], ax.cal_measured[1], HC_TABLE_N);
  calibrated = ax;
  hand = 1; /* the same, on the hand's friction */
  hc_init(&ax);
  ax.theta_max = (float)TMAX;
  hc_set_zero(&ax, 0, 1);
  hc_activate(&ax, 0);
  th = w = duty = 0;
  clear();
  hc_cal(&ax, &P);
  for (int k = 0; k < 60000 && !(seen & (HC_EV_CAL_DONE | HC_EV_CAL_FAILED)); ++k) step();
  run(1);
  check((seen & HC_EV_CAL_DONE) && ax.table.span > 0 && ax.cal_measured[0] == HC_TABLE_N && ax.cal_measured[1] == HC_TABLE_N,
        "spring table measured with the hand's friction (%d, %d points): closing %.2f..%.2f, opening %.2f..%.2f N*m",
        ax.cal_measured[0], ax.cal_measured[1], ax.table.close[0], ax.table.close[HC_TABLE_N - 1], ax.table.open[0],
        ax.table.open[HC_TABLE_N - 1]);
  calibrated_hand = ax;
  hand = 0;

  double r47, r1;
  law();
  free_air();
  rigid(&r47, &r1);
  same_closure();
  near_closed();
  at_start();
  slow_and_rest();
  soft(r47, r1);
  removed();
  puts("r) a spring table off by -0.2..+0.1 N*m, no object");
  table_off(-0.2);
  table_off(-0.1);
  table_off(0.1);
  tighten();
  hand_friction();
  sticking();
  grab();
  no_table();
  stopped();
  noisy(0.01);
  noisy(0.003);
  old_track();
  printf("%s: %d failed\n", fails ? "FAIL" : "ok", fails);
  return fails != 0;
}
