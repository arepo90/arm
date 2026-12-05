/* Control core for one tendon servo; see handctl.h. */
#include "handctl.h"

#include <math.h>
#include <string.h>

#define DEG 0.017453293f
#define BLEND_SPEED (5 * DEG) /* ramp speed at which the baseline is fully the closing/opening curve */
#define CAL_SETTLE_S 0.5f
#define CAL_STEADY_S 0.3f /* calibration records after the finger moved steadily this long */
#define GRIP_SETTLE_S 0.3f /* the grip settled this long: creep counts as slip, a lowered grip pushes in again */
#define GRIP_SIDE_S 0.3f   /* grip: the baseline goes from the opening to the closing curve over this long */
#define GRIP_BACK (0.5f * DEG) /* grip lowered: opened this far, the object pushes back no more than the grip */
#define BLOCKED (30 * DEG)  /* approach: the ramp got this far and the finger never moved */
#define ARM_TRAVEL (5 * DEG) /* approach: stall detection starts once the finger moved this far */
#define ELBOW_MOVING 0.3f    /* hc_elbow: a stall or the torque count while the target closes at least this x approach_speed */
#define ELBOW_SETTLE_S 0.05f /* hc_elbow: ...and has kept its speed about this long (not accelerating) */
#define ELBOW_MIN_SPAN 0.25f /* hc_elbow: the grip reaches grip_max fully bent, over at least this much bend past bend_at (a wobble near full bend asks only a little more) */
#define LEVEL_S 0.3f         /* contact: low-pass of the finger's lag behind the target in free motion */
#define LEVEL_SETTLE_S 0.1f  /* contact: that lag learned this long before a rise counts */
#define LEVEL_KEEP 0.9f      /* contact: it is learned only while the finger moves at least this x the target */
#define ELBOW_STEP 0.01f     /* hc_elbow: the grip follows the bend with this backlash (sensor noise would flip its friction side) */
#define SIGN_LOW 0.03f       /* unsigned current: below this (A) the sign may change... */
#define SIGN_FLIP 0.25f      /* ...or when the model predicts the other sign by this much (A) */
#define I_FADE_S 1.0f        /* without valid readings the current integral fades with this time constant */
#define FIND_SETTLE_S 0.3f   /* hc_find: moving steadily this long before the torque counts as the trend */
#define FIND_BASE_S 0.1f     /* hc_find: low-pass of that trend */
#define FIND_NEAR 0.05f      /* hc_find: pushing at the cap means within this of it, N*m */
#define FIND_K 5.0f          /* hc_find: at least this stiff, N*m/rad, so the finger keeps up with the ramp */
#define FIND_MOVING 0.5f     /* hc_find: once armed, the trend follows whenever the finger moves this fast */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float signf(float v) { return v > 0 ? 1.0f : v < 0 ? -1.0f : 0.0f; }

void hc_default_params(hc_params *p) {
  /* Motor: servo 1 on the weight bench, 2026-10-30 (README section 10). The
   * datasheet gives 0.70 N*m/A, 2.74 ohm, 1.5 V*s/rad. */
  p->k = 0.94f;
  p->r = 1.87f;
  p->ke = 1.25f;
  /* Current loop: the feedforward does most of the work; the integral trims
   * R and Ke errors with a crossover of about i_ki * V / R = 30 rad/s. */
  p->i_kp = 0.10f;
  p->i_ki = 10.0f;
  p->i_max = 1.30f; /* motor current; the servo's own 1.5 A trip sees only |duty| x this */
  p->i_min_duty = 0.06f; /* one 6.5 mA step is then ~0.1 A of motor current */
  p->i_lag = 0.002f;     /* bench: 1 ms filter, 2 ms dead time */
  p->i_hard = 1.40f;
  p->duty_max = 0.95f;
  p->vel_tau = 0.008f;
  /* Impedance: with ~0.012 kg*m^2 at the output, about 11 rad/s, damping ~0.9. */
  p->imp_k = 1.5f;
  p->imp_b = 0.25f;
  p->imp_ki = 3.0f;
  p->imp_i_max = 0.5f;
  p->imp_deadband = 1 * DEG;
  p->accel = 6.0f;
  p->move_speed = 60 * DEG;
  p->open_speed = 60 * DEG;
  p->tension = 0.02f;
  p->wall_k = 5.0f;
  p->wall_b = 0.3f;
  p->wall_min = -5 * DEG;
  p->approach_speed = 35 * DEG;
  p->stall_frac = 0.3f;
  p->stall_time = 0.08f;
  p->contact_tau = 0.15f; /* on the hand's free-air logs (2026-11-25) the lag stayed within 0.12 */
  p->contact_time = 0.03f;
  p->contact_err = 10 * DEG;
  p->grip = 0.25f; //was 0.25
  p->grip_rate = 1.0f;
  p->grip_max = 0.8f; //was 0.8
  p->torque_b = 0.3f;
  p->grip_imp = 0;
  p->grip_k = 1.5f;
  p->grip_wall = 20 * DEG;
  p->slip = 0;
  p->slip_step = 0.05f;
  p->still_band = 0.5f * DEG;
  p->still_time = 0.5f;
  p->cal_speed = 15 * DEG;
  p->track_speed = 90 * DEG;
  p->runaway_speed = 200 * DEG;
  p->runaway_time = 0.05f;
}

void hc_init(hc_axis *a) { memset(a, 0, sizeof *a); }

static int is_ramped(hc_mode m) {
  return m == HC_HOLD || m == HC_RELEASE || m == HC_APPROACH || m == HC_CAL || m == HC_TRACK;
}

static void hold_here(hc_axis *a) {
  a->mode = HC_HOLD;
  a->goal = a->ref = a->theta;
  a->ref_v = 0;
}

/* Position modes continue from the present ramp; the others start one here. */
static void ramp_from_here(hc_axis *a) {
  if (!is_ramped(a->mode)) {
    a->ref = a->theta;
    a->ref_v = 0;
  }
}

static int ramp_done(const hc_axis *a) { return a->ref == a->goal && a->ref_v == 0; }

/* Moves ref toward goal: accelerate, cruise at a->speed, brake to stop on it. */
static void ramp(hc_axis *a, const hc_params *p, float dt) {
  const float d = a->goal - a->ref;
  const float v_want = signf(d) * fminf(a->speed, sqrtf(2.0f * p->accel * fabsf(d)));
  a->ref_v += clampf(v_want - a->ref_v, -p->accel * dt, p->accel * dt);
  a->ref += a->ref_v * dt;
  if (fabsf(d) < 1e-6f || (d > 0 && a->ref > a->goal) || (d < 0 && a->ref < a->goal)) {
    a->ref = a->goal;
    a->ref_v = 0;
  }
}

static float table_at(const float *v, float span, float theta) {
  const float x = theta / span * (HC_TABLE_N - 1);
  if (x <= 0) return v[0];
  if (x >= HC_TABLE_N - 1) return v[HC_TABLE_N - 1];
  const int i = (int)x;
  return v[i] + (x - i) * (v[i + 1] - v[i]);
}

float hc_baseline(const hc_table *t, float theta, float blend) {
  if (t->span <= 0) return 0;
  const float c = table_at(t->close, t->span, theta), o = table_at(t->open, t->span, theta);
  return 0.5f * (c + o) + 0.5f * clampf(blend, -1, 1) * (c - o);
}

float hc_external(const hc_axis *a, const hc_params *p) {
  return p->k * a->i_meas - hc_baseline(&a->table, a->theta, 0);
}

/* Speed from the position difference over the last HC_VEL_N samples (one
 * encoder count per cycle is a big step at 500 Hz), then low-passed. */
static void estimate(hc_axis *a, const hc_params *p, float theta_raw, float dt) {
  const int full = a->hist_n == HC_VEL_N;
  const int oldest = full ? a->hist_i : 0;
  if (a->hist_n > 0) {
    float window = dt;
    for (int k = 0; k < a->hist_n; ++k) {
      if (k != oldest) window += a->hist_dt[k];
    }
    const float raw = (theta_raw - a->hist[oldest]) / window;
    a->omega += (raw - a->omega) * dt / (p->vel_tau + dt);
  }
  a->hist[a->hist_i] = theta_raw;
  a->hist_dt[a->hist_i] = dt;
  a->hist_i = (a->hist_i + 1) % HC_VEL_N;
  if (!full) a->hist_n++;
}

static int still(hc_axis *a, const hc_params *p, float dt) {
  if (fabsf(a->theta - a->still_ref) > p->still_band) {
    a->still_ref = a->theta;
    a->still_t = 0;
    return 0;
  }
  a->still_t += dt;
  return a->still_t >= p->still_time;
}

/* tau* = K(ref - theta) + B(ref_v - w) [+ spring baseline] + integral. */
static float impedance_kb(hc_axis *a, const hc_params *p, float dt, int integrate, int baseline, float k, float b) {
  const float e = a->ref - a->theta;
  float tau = k * e + b * (a->ref_v - a->omega);
  if (baseline) tau += hc_baseline(&a->table, a->ref, a->ref_v / BLEND_SPEED);
  if (integrate && fabsf(e) > p->imp_deadband && !(a->clamped > 0 && e > 0) && !(a->clamped < 0 && e < 0)) {
    /* Calibrating (empty hand, no baseline yet), the integral carries the springs: up to all the
     * torque there is. Elsewhere imp_i_max: what it may add squeezing an object. */
    const float most = a->mode == HC_CAL ? p->k * p->i_max : p->imp_i_max;
    a->imp_i = clampf(a->imp_i + p->imp_ki * e * dt, -most, most);
  }
  return tau + a->imp_i;
}

static float impedance(hc_axis *a, const hc_params *p, float dt, int integrate, int baseline) {
  return impedance_kb(a, p, dt, integrate, baseline, p->imp_k, p->imp_b);
}

/* The same, at least FIND_K stiff, with the damping ratio kept: for sweeps over the stroke without
 * a spring table yet (finding the closed stop, calibrating). The springs' torque then comes from the
 * lag behind the ramp; with the hold law's K = 1.5 N*m/rad, springs stiffening by 0.7 N*m/rad (the
 * hand, 2026-11-04) slow the finger to 2/3 of the ramp's speed. */
static float sweep_impedance(hc_axis *a, const hc_params *p, float dt, int integrate, int baseline) {
  const float k = fmaxf(p->imp_k, FIND_K);
  return impedance_kb(a, p, dt, integrate, baseline, k, p->imp_b * sqrtf(k / fmaxf(p->imp_k, 0.1f)));
}

/* Walls exist only once the zero means "open", and not while homing looks for
 * a new one. hi: closed-side wall, 0 = none. */
static float walls(const hc_axis *a, const hc_params *p, float hi) {
  float tau = 0;
  if (!a->homed || a->mode == HC_HOME) return 0;
  if (hi > 0 && a->theta > hi) tau -= p->wall_k * (a->theta - hi) + p->wall_b * fmaxf(a->omega, 0);
  if (a->theta < p->wall_min) tau += p->wall_k * (p->wall_min - a->theta) - p->wall_b * fminf(a->omega, 0);
  return tau;
}

/* Only the tendon tension: the springs hold the hand open. The damping stops
 * them slamming it open (and the pulley overrunning the finger). Once homed,
 * below 0 the tendon is slack: pull it back, with an integral to beat the
 * gearbox's static friction. */
static float open_step(hc_axis *a, const hc_params *p, float dt) {
  float tau = fmaxf(p->tension, 0) - p->torque_b * a->omega;
  if (!a->homed) return tau;
  if (a->theta < -p->imp_deadband) a->imp_i = clampf(a->imp_i - p->imp_ki * a->theta * dt, 0, p->imp_i_max);
  else if (a->theta >= 0) a->imp_i = 0;
  return tau + p->imp_k * fmaxf(-a->theta, 0) + a->imp_i;
}

static void start_grip(hc_axis *a, const hc_params *p) {
  a->elbow = a->mode == HC_TRACK && a->elbow; /* the elbow's own contact: its grip follows the bend */
  a->mode = HC_GRIP;
  a->contact_at = a->slip_ref = a->theta;
  a->elbow_at = a->theta_max > 0 ? a->theta / a->theta_max : 1; /* the bend whose target is this point */
  a->bend_at = a->elbow_now; /* the arm's bend now (a grab's grip: set when the elbow takes it over) */
  a->wall = a->theta + p->grip_wall;
  if (a->theta_max > 0 && a->wall > a->theta_max) a->wall = a->theta_max;
  a->grip_dir = 1; /* it arrived closing: friction holds back */
  a->grip_side = -1; /* but first the opening curve: a fast or hard contact's extra force goes */
  a->tau_cmd = a->tau - hc_baseline(&a->table, a->theta, 1); /* continue from the present torque */
  a->boost = 0;
  a->phase_t = 0;
  a->lost = 0;
  a->contact_t = 0;
  a->events |= HC_EV_CONTACT;
}

/* Contact, by the finger's lag behind the target: it falls behind contact_tau / imp_k (the
 * impedance's push rising contact_tau) more than it did in free motion, for contact_time. That lag
 * is learned (LEVEL_S low-pass) while the target closes steadily and the finger keeps up; it holds
 * what the spring table gets wrong (0.1-0.2 N*m on the hand), so only something pushing back
 * counts. Not the torque from the current reading: on the hand's free-air logs (2026-11-25) it
 * rose 0.2-0.3 N*m above its own level, the lag (as the impedance's push) at most 0.12; a
 * threshold of 0.08 above the closing curve found 360 contacts in free air, this one 2 (near
 * closed: the fingers meeting). Needs a table: without one the springs' rise is lag too. */
static int lag_rise(hc_axis *a, const hc_params *p, int steady, float dt) {
  const float lag = a->ref - a->theta;
  if (!steady || a->table.span <= 0) {
    a->level_t = a->contact_t = 0;
    return 0;
  }
  if (a->level_t == 0) a->lag_level = lag;
  const float rise = lag - a->lag_level;
  a->contact_t = a->level_t >= LEVEL_SETTLE_S && p->imp_k * rise > p->contact_tau ? a->contact_t + dt : 0;
  if (a->omega >= LEVEL_KEEP * a->ref_v) a->lag_level += rise * dt / (LEVEL_S + dt);
  a->level_t += dt;
  return a->contact_t >= p->contact_time;
}

/* Contact is any of: the finger stopped while the ramp goes on (works without
 * a table: a position offset doesn't change the speed); the finger fell behind
 * the ramp more than in free motion (lag_rise); the ramp got far ahead of it.
 * The same as the elbow's (elbow_contact), so a voice "close" and a full bend
 * find an object at the same point. */
static float approach_step(hc_axis *a, const hc_params *p, float dt) {
  ramp(a, p, dt);
  const float tau = impedance(a, p, dt, 0, 1);
  const int table = a->table.span > 0;
  const int cruising = a->ref_v >= 0.8f * a->speed;
  /* Taking up slack is free motion too: arm only after real travel. */
  if (!a->armed && cruising && a->omega >= 0.5f * a->ref_v && a->theta - a->start >= ARM_TRAVEL) a->armed = 1;
  if (a->armed && cruising && a->omega < p->stall_frac * a->ref_v) a->stall_t += dt;
  else a->stall_t = 0;
  const int behind = lag_rise(a, p, a->armed && cruising, dt);
  if (a->stall_t >= p->stall_time || behind || (table && a->ref - a->theta > p->contact_err) ||
      (!a->armed && a->ref - a->start >= BLOCKED)) {
    start_grip(a, p);
  } else if (ramp_done(a)) {
    a->mode = HC_HOLD;
    a->events |= HC_EV_NO_CONTACT;
  }
  return tau;
}

/* hc_elbow while tracking: contact, for a target that moves as the arm bends. The target far
 * ahead of the finger (contact_err; without a table, BLOCKED ahead of a finger that never moved);
 * or, once the target closes steadily and the finger has moved ARM_TRAVEL with it (from rest it
 * first has to break away), a stall or the lag's rise (lag_rise), as a grab's. Nothing while the
 * arm straightens. */
static void elbow_contact(hc_axis *a, const hc_params *p, float dt) {
  const int table = a->table.span > 0;
  const int closing = a->goal > a->ref && a->ref_v >= ELBOW_MOVING * p->approach_speed;
  const int steady = fabsf(a->ref_v - a->elbow_v) <= 0.15f * p->approach_speed;
  a->elbow_v += (a->ref_v - a->elbow_v) * dt / (ELBOW_SETTLE_S + dt);
  if (a->theta < a->start) a->start = a->theta;
  if (!closing) a->elbow_from = a->theta; /* at rest, slow or opening: travel counts from here */
  const int moved = closing && steady && a->theta - a->elbow_from >= ARM_TRAVEL;
  a->stall_t = moved && a->omega < p->stall_frac * a->ref_v ? a->stall_t + dt : 0;
  const int behind = lag_rise(a, p, moved, dt);
  if (a->goal <= a->ref) return;
  if (a->stall_t >= p->stall_time || behind || (table && a->ref - a->theta > p->contact_err) ||
      (a->theta - a->start < ARM_TRAVEL && a->ref - a->start >= BLOCKED)) {
    start_grip(a, p);
  }
}

/* Grip torque on the object = motor torque - spring baseline. The baseline
 * includes the gearbox friction of the last motion: after closing onto the
 * object (or raising the grip) friction holds back, so the closing curve;
 * after lowering the grip, the opening curve. The damping and the wall stop
 * the finger if the object goes away.
 *
 * With grip_imp the grip is impedance instead: a target tau_cmd/grip_k past
 * the contact point, and tau* = grip_k (target - theta) - B w + baseline(theta).
 * On a rigid object the force is tau_cmd; a softer one gives way and gets
 * less, tau_cmd * k_obj / (grip_k + k_obj). Without the object the finger
 * closes only to the target. The baseline is taken at theta, not at the
 * target: the springs are stretched to where the finger is. */
float hc_elbow_grip(const hc_axis *a, const hc_params *p, float closure) {
  const float bend = clampf((closure - a->bend_at) / fmaxf(1 - a->bend_at, ELBOW_MIN_SPAN), 0, 1);
  return p->grip + bend * fmaxf(p->grip_max - p->grip, 0);
}

static float grip_step(hc_axis *a, const hc_params *p, float dt) {
  const float target = fminf((a->elbow ? hc_elbow_grip(a, p, a->elbow_now) : p->grip) + a->boost, p->grip_max);
  if (target > a->tau_cmd) {
    a->grip_dir = 1;
  } else if (target < a->tau_cmd) {
    if (a->grip_dir > 0) a->relax_at = a->theta;
    a->grip_dir = -1;
  }
  a->tau_cmd += clampf(target - a->tau_cmd, -p->grip_rate * dt, p->grip_rate * dt);
  if (a->tau_cmd != target) a->phase_t = 0;
  else a->phase_t += dt;
  /* Lowered: the opening curve lets the object push the finger back to the new grip; settled, the
   * closing curve again, so the finger can push in to it. Left on the opening curve the motor gives
   * twice the friction less than pushing in takes (up to 0.8 N*m on the hand): the grip is only a
   * ceiling, and an object found with more force than the grip (a fast or hard contact) was held
   * with almost none (simulated with the hand's friction, 2026-11-26). Back over GRIP_SIDE_S: that
   * step at once drove the finger into a hard object, and the friction held 0.1 N*m too much. Back
   * at once if the finger opens GRIP_BACK: the object's extra force has gone, and what opens it now
   * is the table's error; left to open further, it came back fast and hit the object again. */
  if (a->grip_dir < 0 && (a->phase_t >= GRIP_SETTLE_S || a->theta < a->relax_at - GRIP_BACK)) {
    a->grip_dir = 1;
    a->phase_t = 0;
  }
  a->grip_side = a->grip_dir < 0 ? -1 : fminf(a->grip_side + 2 * dt / GRIP_SIDE_S, 1);
  if (a->phase_t < GRIP_SETTLE_S) {
    a->slip_ref = a->theta;
  } else if (p->slip > 0 && a->theta - a->slip_ref > p->slip && target < p->grip_max) {
    a->boost += p->slip_step;
    a->slip_ref = a->theta;
    a->phase_t = 0;
    a->events |= HC_EV_SLIP;
  }
  const float base = hc_baseline(&a->table, a->theta, a->grip_side);
  if (p->grip_imp > 0) {
    const float k = fmaxf(p->grip_k, 0.05f);
    a->goal = a->ref = a->contact_at + a->tau_cmd / k;
    a->ref_v = 0;
    /* Object gone: the finger ends up at the target, or at the wall. */
    if (!a->lost && a->theta > a->contact_at + fminf(0.5f * p->grip_wall, 0.75f * (a->ref - a->contact_at))) {
      a->lost = 1;
      a->events |= HC_EV_LOST;
    }
    return k * (a->ref - a->theta) - p->imp_b * a->omega + base;
  }
  if (!a->lost && a->theta > a->contact_at + 0.5f * p->grip_wall) {
    a->lost = 1;
    a->events |= HC_EV_LOST;
  }
  return base + a->tau_cmd - p->torque_b * a->omega;
}

/* Impedance toward a far goal, the torque capped. The finger follows the ramp until something
 * stops it; then the ramp runs ahead, tau* rises to the cap, and once the finger has been still
 * there for find_time, that is the stop. The cap follows the torque closing has taken while the
 * finger moved (strong springs can need several times more near closed than near open), plus
 * find_push: a fixed cap would stall wherever the springs reach it.
 *
 * Stiffer than the hold law (sweep_impedance): with the hold law's stiffness the finger slowed
 * behind the ramp on the hand's springs, the trend stopped following, and it stalled 0.15 N*m
 * later, short of the stop (2026-11-04). */
static float find_step(hc_axis *a, const hc_params *p, float dt) {
  ramp(a, p, dt);
  float tau = sweep_impedance(a, p, dt, 0, 1);
  const int steady = a->omega >= 0.7f * a->speed && a->ref_v >= 0.9f * a->speed;
  a->find_steady = steady ? a->find_steady + dt : 0;
  if (!a->find_armed && a->find_steady >= FIND_SETTLE_S) {
    a->find_base = a->tau;
    a->find_armed = 1;
  } else if (a->find_armed && a->omega >= FIND_MOVING * a->speed) {
    a->find_base += (a->tau - a->find_base) * dt / (FIND_BASE_S + dt);
  }
  const float top = p->k * fminf(p->i_max, p->i_hard); /* the most the current loop can give */
  float cap = a->find_armed ? a->find_base + a->find_push : a->find_cap;
  a->find_limited = cap >= top;
  if (cap > top) cap = top;
  if (tau > cap) tau = cap;
  if (tau >= cap - FIND_NEAR && fabsf(a->omega) < 0.25f * a->speed) a->stall_t += dt;
  else a->stall_t = 0;
  if (a->stall_t >= a->find_time) {
    a->found_at = a->theta;
    hold_here(a);
    a->events |= HC_EV_STOP;
  } else if (ramp_done(a)) {
    hold_here(a);
    a->events |= HC_EV_NO_STOP;
  }
  return tau;
}

static void cal_add(hc_axis *a, int curve, float tau) {
  const float x = a->theta / a->cal_span * (HC_TABLE_N - 1);
  if (x < 0 || x > HC_TABLE_N - 1) return;
  const int i = (int)x;
  const float f = x - i;
  a->cal_w[curve][i] += 1 - f;
  a->cal_s[curve][i] += (1 - f) * tau;
  if (i + 1 < HC_TABLE_N) {
    a->cal_w[curve][i + 1] += f;
    a->cal_s[curve][i + 1] += f * tau;
  }
}

/* Averages per point; points without samples are interpolated, or
 * extrapolated from the two nearest at the ends. How many were measured;
 * 0 if too few. */
static int cal_fill(float *v, const float *w, const float *s) {
  int valid[HC_TABLE_N], n = 0;
  for (int i = 0; i < HC_TABLE_N; ++i) {
    valid[i] = w[i] >= 2.0f;
    if (valid[i]) {
      v[i] = s[i] / w[i];
      ++n;
    }
  }
  if (n < 2) return 0;
  for (int i = 0; i < HC_TABLE_N; ++i) {
    if (valid[i]) continue;
    int lo = i - 1, hi = i + 1;
    while (lo >= 0 && !valid[lo]) --lo;
    while (hi < HC_TABLE_N && !valid[hi]) ++hi;
    if (lo >= 0 && hi < HC_TABLE_N) v[i] = v[lo] + (v[hi] - v[lo]) * (i - lo) / (float)(hi - lo);
  }
  for (int i = 0; i < HC_TABLE_N; ++i) { /* ends: the line through the two nearest */
    if (valid[i]) break;
    int a = i + 1;
    while (!valid[a]) ++a;
    int b = a + 1;
    while (!valid[b]) ++b;
    v[i] = v[a] + (v[b] - v[a]) * (i - a) / (float)(b - a);
  }
  for (int i = HC_TABLE_N - 1; i >= 0; --i) {
    if (valid[i]) break;
    int a = i - 1;
    while (!valid[a]) --a;
    int b = a - 1;
    while (!valid[b]) --b;
    v[i] = v[a] + (v[b] - v[a]) * (i - a) / (float)(b - a);
  }
  return n;
}

static void cal_finish(hc_axis *a) {
  hc_table t;
  a->mode = HC_OPEN;
  a->imp_i = 0;
  a->cal_measured[0] = cal_fill(t.close, a->cal_w[0], a->cal_s[0]);
  a->cal_measured[1] = cal_fill(t.open, a->cal_w[1], a->cal_s[1]);
  if (!a->cal_measured[0] || !a->cal_measured[1]) {
    a->events |= HC_EV_CAL_FAILED;
    return;
  }
  for (int i = 0; i < HC_TABLE_N; ++i) {
    if (t.close[i] < t.open[i]) t.close[i] = t.open[i] = 0.5f * (t.close[i] + t.open[i]);
  }
  t.span = a->cal_span;
  a->table = t;
  a->events |= HC_EV_CAL_DONE;
}

/* Settle at 0, close slowly to the limit, wait, open slowly. Records the
 * measured torque once the finger has moved steadily with the ramp for a
 * while (after a reversal, friction takes time to settle). The integral keeps
 * the finger close to the ramp without a baseline. */
static float cal_step(hc_axis *a, const hc_params *p, float dt) {
  ramp(a, p, dt);
  const float tau = sweep_impedance(a, p, dt, 1, 0);
  const int moving = fabsf(a->ref_v) >= 0.9f * a->speed && a->omega * a->ref_v > 0 &&
                     fabsf(a->omega - a->ref_v) < 0.5f * fabsf(a->ref_v);
  a->stall_t = moving ? a->stall_t + dt : 0; /* reused: how long it has moved steadily */
  const int steady = a->stall_t >= CAL_STEADY_S;
  switch (a->cal_phase) {
    case 0:
      if (ramp_done(a) && (a->phase_t += dt) >= CAL_SETTLE_S) {
        a->cal_phase = 1;
        a->goal = a->cal_span;
      }
      break;
    case 1:
      if (steady) cal_add(a, 0, p->k * a->i_meas);
      if (ramp_done(a)) {
        a->cal_phase = 2;
        a->phase_t = 0;
      }
      break;
    case 2:
      if ((a->phase_t += dt) >= CAL_SETTLE_S) {
        a->cal_phase = 3;
        a->goal = 0;
      }
      break;
    default:
      if (steady) cal_add(a, 1, p->k * a->i_meas);
      if (ramp_done(a)) cal_finish(a);
      break;
  }
  return tau;
}

/* I* -> duty. Model feedforward plus PI; the duty is kept where the model
 * current stays under i_hard, and the integral stops while that clamps. The
 * PI acts only on valid readings; otherwise the integral holds what it learned
 * (it corrects the model's R and Ke) and the feedforward alone sets the current. */
static float current_loop(hc_axis *a, const hc_params *p, float dt) {
  const float v = a->volts;
  const float bemf = p->ke * a->omega;
  const float e = a->i_valid ? a->i_ref - a->i_meas : 0;
  /* Without readings, fade back to the model: a correction learned in other
   * conditions must not keep the duty where readings can't fix it. */
  if (!a->i_valid) a->i_int -= a->i_int * dt / I_FADE_S;
  const float u = (p->r * a->i_ref + bemf) / v + p->i_kp * e + a->i_int;
  const float lo = fmaxf((bemf - p->r * p->i_hard) / v, -p->duty_max);
  const float hi = fminf((bemf + p->r * p->i_hard) / v, p->duty_max);
  if (!((u >= hi && e > 0) || (u <= lo && e < 0))) a->i_int = clampf(a->i_int + p->i_ki * e * dt, -0.5f, 0.5f);
  return u < lo ? lo : u > hi ? hi : u;
}

float hc_step(hc_axis *a, const hc_params *p, float theta_raw, float i_meas, hc_current_kind i_kind, float volts,
              float dt) {
  dt = clampf(dt, 1e-4f, 0.05f);
  estimate(a, p, theta_raw, dt);
  a->theta = theta_raw - a->zero;
  a->volts = volts > 1.0f ? volts : 8.0f;
  /* The motor current the last duty should give, by the model. */
  const float predicted = (a->duty * a->volts - p->ke * a->omega) / p->r;
  a->i_valid = 1;
  if (i_kind == HC_I_SUPPLY) {
    /* Supply current flows only while the motor drives (its current has the
     * duty's sign); back-driven, the reading is ~0. At low duty one 6.5 mA
     * step is a lot of motor current. The reading lags: divide by the duty it
     * saw, and only while the duty is steady. Otherwise use the model. */
    const float seen = a->duty_seen;
    a->i_valid = seen >= p->i_min_duty && fabsf(fabsf(a->duty) - seen) <= 0.2f * seen && predicted * a->duty > 0;
    i_meas = a->i_valid ? fabsf(i_meas) / seen * signf(a->duty) : predicted;
  } else if (i_kind == HC_I_MAGNITUDE) {
    /* Magnitude only. A current can't change sign without passing near zero,
     * so the sign is kept, and re-decided by the motor model (last duty, back-
     * EMF) only when the reading is small or the model clearly disagrees. Near
     * zero predicted current a model error would otherwise flip it back and
     * forth (a motor back-driven fast, with Ke off by 20 %). */
    const float mag = fabsf(i_meas);
    const float s = fabsf(predicted) > 0.02f ? signf(predicted) : a->i_ref < 0 ? -1.0f : 1.0f;
    if (a->i_sign == 0 || mag < SIGN_LOW || (fabsf(predicted) > SIGN_FLIP && s != a->i_sign)) a->i_sign = (int)s;
    i_meas = mag * a->i_sign;
  }
  a->i_meas = i_meas;
  if (a->mode == HC_OFF) {
    a->tau = a->i_ref = a->duty = a->i_int = 0;
    return 0;
  }

  float tau = 0, hi = a->theta_max;
  switch (a->mode) {
    case HC_HOLD:
      ramp(a, p, dt);
      tau = impedance(a, p, dt, ramp_done(a), 1);
      break;
    case HC_OPEN:
      tau = open_step(a, p, dt);
      break;
    case HC_HOME:
      tau = fmaxf(p->tension, 0) - p->torque_b * a->omega;
      if (still(a, p, dt)) {
        hc_set_zero(a, theta_raw, 1);
        a->mode = HC_OPEN;
        a->imp_i = 0;
        a->events |= HC_EV_HOMED;
      }
      break;
    case HC_TORQUE:
      tau = a->tau_cmd - p->torque_b * a->omega;
      break;
    case HC_CAL:
      tau = cal_step(a, p, dt);
      break;
    case HC_APPROACH:
      tau = approach_step(a, p, dt);
      break;
    case HC_GRIP:
      tau = grip_step(a, p, dt);
      hi = a->wall;
      break;
    case HC_RELEASE:
      ramp(a, p, dt);
      tau = impedance(a, p, dt, 0, 1);
      if (ramp_done(a)) {
        a->mode = HC_OPEN;
        a->imp_i = 0;
        a->events |= HC_EV_OPENED;
      }
      break;
    case HC_TRACK:
      /* No integral: against an object it would keep winding up, and the
       * force would no longer be K x (goal - theta). */
      ramp(a, p, dt);
      tau = impedance(a, p, dt, 0, 1);
      if (a->elbow) elbow_contact(a, p, dt);
      break;
    case HC_FIND:
      tau = find_step(a, p, dt);
      if (a->mode == HC_FIND) hi = 0; /* looking past the closed limit */
      break;
    default:
      break;
  }
  tau += walls(a, p, hi);
  const float top = p->k * p->i_max;
  a->clamped = tau < p->tension ? -1 : tau > top ? 1 : 0;
  a->tau = clampf(tau, p->tension, top);
  a->i_ref = a->tau / p->k;
  a->duty = current_loop(a, p, dt);
  a->duty_seen += (fabsf(a->duty) - a->duty_seen) * dt / (p->i_lag + dt);

  if (fabsf(a->omega) > p->runaway_speed) {
    if ((a->runaway_t += dt) >= p->runaway_time) {
      hc_off(a);
      a->events |= HC_EV_RUNAWAY;
    }
  } else {
    a->runaway_t = 0;
  }
  return a->duty;
}

void hc_activate(hc_axis *a, float theta_raw) {
  a->hist_n = a->hist_i = 0;
  a->i_sign = 0;
  a->duty_seen = 0;
  a->omega = 0;
  a->theta = theta_raw - a->zero;
  a->duty = a->tau = a->i_ref = 0;
  a->i_int = a->imp_i = 0;
  a->clamped = 0;
  a->runaway_t = 0;
  hold_here(a);
}

void hc_off(hc_axis *a) {
  a->mode = HC_OFF;
  a->duty = a->tau = a->i_ref = a->i_int = a->imp_i = 0;
}

void hc_set_zero(hc_axis *a, float theta_raw, int homed) {
  const float shift = theta_raw - a->zero; /* the new zero, in the old frame */
  a->zero = theta_raw;
  a->theta -= shift;
  a->goal -= shift;
  a->ref -= shift;
  a->contact_at -= shift;
  a->wall -= shift;
  a->slip_ref -= shift;
  a->still_ref -= shift;
  a->start -= shift;
  a->homed = homed;
}

/* Stops the commanded motion. A grip is already still, so it keeps gripping;
 * tracking keeps its target where it is now (pressing on an object, the force
 * stays). Anything else holds where the finger is. */
const char *hc_hold(hc_axis *a) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (a->mode == HC_GRIP) return 0;
  if (a->mode == HC_TRACK) {
    a->goal = a->ref;
    a->ref_v = 0;
    a->elbow = 0; /* no longer the elbow's: it looks for no contact */
    return 0;
  }
  hold_here(a);
  return 0;
}

const char *hc_move(hc_axis *a, const hc_params *p, float goal) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (a->homed) {
    if (goal < 0) goal = 0;
    if (a->theta_max > 0 && goal > a->theta_max) goal = a->theta_max;
  }
  ramp_from_here(a);
  a->mode = HC_HOLD;
  a->goal = goal;
  a->speed = p->move_speed;
  return 0;
}

const char *hc_torque(hc_axis *a, float tau) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed || a->theta_max <= 0) return "needs home and a closed limit (max), so the walls can stop it";
  a->mode = HC_TORQUE;
  a->tau_cmd = tau;
  return 0;
}

const char *hc_open(hc_axis *a) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  a->mode = HC_OPEN;
  a->imp_i = 0;
  return 0;
}

const char *hc_home(hc_axis *a) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  a->mode = HC_HOME;
  a->still_ref = a->start = a->theta; /* start: hc_set_zero shifts it, so after homing |start| = how far it opened */
  a->still_t = 0;
  return 0;
}

const char *hc_cal(hc_axis *a, const hc_params *p) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed || a->theta_max <= 0) return "needs home and a closed limit (max)";
  ramp_from_here(a);
  a->mode = HC_CAL;
  a->cal_phase = 0;
  a->cal_span = a->theta_max;
  a->goal = 0;
  a->speed = p->cal_speed;
  a->stall_t = 0;
  a->phase_t = 0;
  a->imp_i = 0;
  memset(a->cal_w, 0, sizeof a->cal_w);
  memset(a->cal_s, 0, sizeof a->cal_s);
  return 0;
}

const char *hc_grab(hc_axis *a, const hc_params *p) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed || a->theta_max <= 0) return "needs home and a closed limit (max)";
  if (a->mode == HC_GRIP) { /* again while gripping: grip_max */
    a->boost = p->grip_max;
    return 0;
  }
  ramp_from_here(a);
  a->mode = HC_APPROACH;
  a->goal = a->theta_max;
  a->speed = p->approach_speed;
  a->start = a->ref;
  a->armed = 0;
  a->stall_t = a->contact_t = a->level_t = 0;
  return 0;
}

const char *hc_release(hc_axis *a, const hc_params *p) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  ramp_from_here(a);
  a->mode = HC_RELEASE;
  a->goal = 0;
  a->speed = p->open_speed;
  a->boost = 0;
  return 0;
}

const char *hc_find(hc_axis *a, const hc_params *p, float speed, float cap, float push, float travel,
                    float stall_time) {
  (void)p;
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed) return "needs home (0 = open)";
  if (speed <= 0 || cap <= 0 || push <= FIND_NEAR || travel <= 0) {
    return "speed, torque cap and travel must be above 0, the push above 0.05 N*m";
  }
  ramp_from_here(a);
  a->mode = HC_FIND;
  a->goal = a->ref + travel;
  a->speed = speed;
  a->find_cap = cap;
  a->find_push = push;
  a->find_time = stall_time;
  a->find_base = a->find_steady = 0;
  a->find_armed = a->find_limited = 0;
  a->stall_t = 0;
  a->imp_i = 0;
  return 0;
}

const char *hc_track(hc_axis *a, const hc_params *p, float goal) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed || a->theta_max <= 0) return "needs home and a closed limit (max)";
  if (goal < 0) goal = 0;
  if (goal > a->theta_max) goal = a->theta_max;
  if (a->mode == HC_GRIP && p->grip_imp > 0) {
    a->ref_v = 0; /* from the grip's target: the force carries on */
  } else {
    ramp_from_here(a);
  }
  if (a->mode != HC_TRACK) a->imp_i = 0;
  a->mode = HC_TRACK;
  a->elbow = 0;
  a->goal = goal;
  a->speed = p->track_speed;
  return 0;
}

const char *hc_elbow(hc_axis *a, const hc_params *p, float closure) {
  if (a->mode == HC_OFF) return "not under Teensy control";
  if (!a->homed || a->theta_max <= 0) return "needs home and a closed limit (max)";
  if (a->mode == HC_FIND || a->mode == HC_CAL || a->mode == HC_HOME) return "busy homing or calibrating";
  closure = clampf(closure, 0, 1);
  /* The bend an elbow grip follows: it turns back only once the closure has gone ELBOW_STEP the other
   * way, so noise up to 2 x ELBOW_STEP peak to peak doesn't move it. */
  if (a->mode != HC_GRIP || !a->elbow || closure <= 0 || closure >= 1) a->elbow_now = closure;
  else if (closure > a->elbow_now + ELBOW_STEP) a->elbow_now = closure - ELBOW_STEP;
  else if (closure < a->elbow_now - ELBOW_STEP) a->elbow_now = closure + ELBOW_STEP;
  if (a->mode == HC_GRIP) {
    if (!a->elbow) a->bend_at = closure; /* a grab's grip: more only with bending on from here */
    a->elbow = 1; /* a grab's grip too: the elbow's from here */
    /* grip_step reads the bend. Past the contact (LOST) the grip goes on: a very soft object pushes
     * back too little to tell from none (less than the friction), and following the arm again
     * pressed it deeper each time. Straightening lets go. */
    if (closure > 0 && closure >= a->elbow_at - HC_ELBOW_LET_GO) return 0;
    a->events |= HC_EV_LET_GO;
  }
  if (a->mode != HC_TRACK || !a->elbow) { /* start tracking; after a grip from where the finger is: its force ends */
    ramp_from_here(a);
    a->mode = HC_TRACK;
    a->elbow = 1;
    a->elbow_now = closure;
    a->elbow_v = a->ref_v;
    a->imp_i = 0;
    a->start = a->elbow_from = a->theta;
    a->stall_t = a->contact_t = a->level_t = 0;
  }
  a->goal = closure * a->theta_max;
  a->speed = a->goal > a->ref ? p->approach_speed : p->track_speed;
  return 0;
}

unsigned hc_take_events(hc_axis *a) {
  const unsigned e = a->events;
  a->events = 0;
  return e;
}

const char *hc_mode_name(hc_mode m) {
  static const char *const names[HC_MODES] = {"off", "hold",     "open", "home",    "torque",
                                               "cal", "approach", "grip", "release", "track", "find"};
  return (unsigned)m < HC_MODES ? names[m] : "?";
}
