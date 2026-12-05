/* Control core for one tendon servo in PWM mode: Delivery 2, torque control
 * from current (README section 9). Plain C11, no platform code, no heap, so
 * it runs the same on the Teensy (src/torque/), in the host test
 * (test/torquesim/) and on bare metal later.
 *
 * Frame: everything is in the closing frame at the servo's output shaft.
 * Positive angle, speed, torque, current and duty all close the hand (or
 * lift the weight on the bench). The caller converts the servo's registers.
 *
 * Structure, inner to outer:
 *   current loop   I* -> duty: motor-model feedforward (R*I* + Ke*w)/V plus a
 *                  PI on the measured current. The duty is clamped so the
 *                  model current can't pass i_hard, whatever the sensor lag.
 *                  The ST3215 reads supply current (|duty| x motor current,
 *                  ~0 while back-driven): the PI then corrects only while the
 *                  reading means something, and the model fills in.
 *   torque         I* = tau* / k, with tau* clamped to [tension, k * i_max].
 *                  "tension" > 0 means the motor never pushes the tendon:
 *                  the springs do all the opening, so it can't go slack.
 *   modes          what tau* is: impedance around a ramped position (hold,
 *                  move, approach, release, calibration, tracking an input),
 *                  a pure torque, or the grip: a torque on top of the spring
 *                  baseline, or (grip_imp) impedance around a target past the
 *                  contact point, so the force follows from where the target
 *                  is and how stiff the object is. The torque modes add
 *                  damping, so nothing moves fast on its own.
 *                  Virtual walls at the open and closed limits apply in
 *                  every mode once homed.
 *   grasp          approach -> contact -> grip -> release, per servo.
 *
 * Units: rad, rad/s, N*m, A, V, s; duty is a fraction (-1..1). */
#ifndef HANDCTL_H
#define HANDCTL_H

#ifdef __cplusplus
extern "C" {
#endif

#define HC_TABLE_N 16 /* spring baseline points, evenly from 0 to the span */
#define HC_VEL_N 8    /* velocity: position difference over this many samples */

typedef enum {
  HC_OFF = 0,  /* no output (duty 0) */
  HC_HOLD,     /* impedance around a goal, reached by a ramp */
  HC_OPEN,     /* only the tendon tension: the springs hold the hand open */
  HC_HOME,     /* HC_OPEN until still, then that position becomes 0 */
  HC_TORQUE,   /* pure torque command (weight bench test) */
  HC_CAL,      /* spring baseline sweep: close slowly, open slowly */
  HC_APPROACH, /* grasp: closing until contact */
  HC_GRIP,     /* grasp: grip torque on the object */
  HC_RELEASE,  /* opening at a limited speed, then HC_OPEN */
  HC_TRACK,    /* impedance around a goal the caller keeps moving (an input such as the elbow), no integral */
  HC_FIND,     /* closing slowly, torque capped just above what closing takes, until it stalls: the closed stop */
  HC_MODES
} hc_mode;

/* What the servo's current reading is (hc_step's i_kind). */
typedef enum {
  HC_I_SIGNED = 0,    /* motor current, with its sign */
  HC_I_MAGNITUDE = 1, /* motor current, magnitude only */
  HC_I_SUPPLY = 2,    /* supply current, magnitude: about |duty| x motor current; ~0 while back-driven */
} hc_current_kind;

/* Events, each reported once through hc_take_events(). */
enum {
  HC_EV_HOMED = 1 << 0,
  HC_EV_CONTACT = 1 << 1,
  HC_EV_NO_CONTACT = 1 << 2, /* reached the closed limit without contact; holds there */
  HC_EV_LOST = 1 << 3,       /* gripping, the finger closed well past the contact point */
  HC_EV_SLIP = 1 << 4,       /* the finger crept: grip raised */
  HC_EV_OPENED = 1 << 5,     /* release finished */
  HC_EV_CAL_DONE = 1 << 6,
  HC_EV_CAL_FAILED = 1 << 7,
  HC_EV_RUNAWAY = 1 << 8, /* moving faster than any command asks: output stopped (HC_OFF) */
  HC_EV_STOP = 1 << 9,    /* hc_find: stalled at found_at; now holding there */
  HC_EV_NO_STOP = 1 << 10, /* hc_find: no stall within the travel; holding */
  HC_EV_LET_GO = 1 << 11,  /* hc_elbow: the arm straightened past the contact point; tracking again */
};

/* Shared by all servos (same motor model). Defaults: hc_default_params(). */
typedef struct {
  /* Motor model, at the output shaft. */
  float k;  /* torque constant, N*m/A */
  float r;  /* winding resistance, ohm */
  float ke; /* back-EMF, V per rad/s */
  /* Current loop. */
  float i_kp;     /* duty per A */
  float i_ki;     /* duty per A*s */
  float i_max;    /* |I*| limit, A */
  float i_min_duty; /* supply reading: used only at |duty| >= this, with the motor driving */
  float i_lag;      /* supply reading: how far it lags the duty, s */
  float i_hard;   /* the duty never makes the model current exceed this, A */
  float duty_max; /* |duty| limit */
  float vel_tau;  /* velocity low-pass, s */
  /* Impedance: tau* = K(ref - theta) + B(ref_v - w) + baseline + integral. */
  float imp_k;        /* N*m/rad */
  float imp_b;        /* N*m*s/rad */
  float imp_ki;       /* N*m per rad*s; holding and calibrating only */
  float imp_i_max;    /* N*m */
  float imp_deadband; /* rad: no integration closer than this (no hunting) */
  float accel;        /* ramp acceleration, rad/s^2 */
  float move_speed;   /* rad/s */
  float open_speed;   /* release speed, rad/s */
  float tension;      /* lowest torque ever commanded, N*m (< 0 lets the motor unwind) */
  /* Virtual walls: tau -= wall_k * depth + wall_b * speed into the wall. */
  float wall_k;   /* N*m/rad */
  float wall_b;   /* N*m*s/rad */
  float wall_min; /* rad: the open-side wall (below 0) */
  /* Grasp. */
  float approach_speed; /* rad/s */
  float stall_frac;     /* contact: speed below this fraction of the ramp's... */
  float stall_time;     /* ...for this long, s */
  float contact_tau;    /* contact: the finger behind the target more than in free motion, as the impedance's
                           push (imp_k x that lag), N*m (needs a table)... */
  float contact_time;   /* ...for this long, s */
  float contact_err;    /* contact: ramp ahead of the finger by this much, rad (needs a table) */
  float grip;           /* torque on the object, N*m (above the spring baseline); with grip_imp, on a rigid one */
  float grip_rate;      /* N*m/s */
  float grip_max;       /* N*m, with slip raises */
  float torque_b;       /* damping in the torque modes (open, home, torque, grip), N*m*s/rad */
  float grip_imp;       /* 1: the grip is impedance around a target grip/grip_k past the contact point; 0: torque */
  float grip_k;         /* grip_imp: stiffness around that target, N*m/rad */
  float grip_wall;      /* the finger may close this far past the contact point, rad */
  float slip;           /* creep that raises the grip, rad; 0 = off */
  float slip_step;      /* N*m */
  /* Homing, calibration, protection. */
  float still_band;    /* rad */
  float still_time;    /* s */
  float cal_speed;     /* rad/s */
  float track_speed;   /* HC_TRACK: fastest the goal is followed, rad/s */
  float runaway_speed; /* rad/s */
  float runaway_time;  /* s */
} hc_params;

/* Spring baseline: the torque needed to keep closing (spring + friction) and
 * to open slowly (spring - friction), from hc_cal(). */
typedef struct {
  float close[HC_TABLE_N];
  float open[HC_TABLE_N];
  float span; /* rad, angle of the last point; 0 = no table */
} hc_table;

typedef struct {
  /* Configuration, kept by the caller. */
  float theta_max; /* closed limit, rad from open; 0 = not set */
  hc_table table;
  int homed; /* 0 means positions are relative to where the servo connected */
  float zero; /* raw angle that is 0 (open) */

  /* State. Read-only for the caller. */
  hc_mode mode;
  float theta, omega;     /* from 0, low-passed speed */
  float goal, ref, ref_v; /* position modes: goal, ramp position and speed */
  float speed;            /* this ramp's speed */
  float tau_cmd;          /* torque mode command; grip mode: grip now */
  float tau, i_ref, i_meas, duty, volts; /* last cycle; i_meas: measured, or the model's if !i_valid */
  int i_valid;            /* the reading said something about the motor current this cycle */
  float duty_seen;        /* |duty| as the lagging reading sees it */
  float imp_i, i_int;     /* integrators */
  int i_sign;             /* unsigned current reading: its present sign */
  int clamped;            /* tau* hit a limit last cycle: -1 low, 1 high */
  float contact_at, wall, slip_ref, boost;
  float stall_t, contact_t, still_t, still_ref, runaway_t, phase_t;
  float lag_level, level_t; /* contact: the finger's lag behind the target in free motion, how long it was learned */
  float start; /* approach: where it started */
  float find_cap, find_push, find_time; /* hc_find: torque cap until it moves, margin over the trend, stall time */
  float find_base, find_steady;  /* hc_find: torque closing takes (trend), how long it has moved steadily */
  int find_armed;                /* hc_find: the trend is known: the cap is find_base + find_push */
  int find_limited;              /* hc_find: the stall was at the motor's torque limit, not above the trend */
  float found_at;                /* hc_find: where it stalled */
  int elbow;          /* hc_elbow drives it: contact detection while tracking, the grip follows the bend */
  float elbow_now;    /* hc_elbow: the bend the grip follows, 0..1 (the closure, gripping with a backlash) */
  float elbow_at;     /* grip: the bend whose target is the contact point (contact_at / theta_max): it lets go below */
  float bend_at;      /* grip: the arm's bend when the grip began following it (the contact, or taking over a grab's) */
  float elbow_from, elbow_v; /* hc_elbow: where the finger was when the target last started closing; its speed, low-passed */
  int armed;   /* approach: the finger has moved, stall detection on */
  int lost;    /* grip: HC_EV_LOST reported */
  int grip_dir; /* grip: +1 last change closed (raised the grip), -1 opened */
  float grip_side; /* grip: the friction side of the baseline, -1 opening .. +1 closing curve */
  float relax_at;  /* grip: where the finger was when the grip was last lowered */
  int cal_phase;
  float cal_span;
  float cal_w[2][HC_TABLE_N], cal_s[2][HC_TABLE_N];
  int cal_measured[2]; /* hc_cal: points of the closing, opening curve measured; the rest filled in */
  float hist[HC_VEL_N], hist_dt[HC_VEL_N];
  int hist_i, hist_n;
  unsigned events;
} hc_axis;

void hc_default_params(hc_params *p);
void hc_init(hc_axis *a); /* clears everything, configuration included */

/* The servo starts or stops being driven. Activating holds where it is. */
void hc_activate(hc_axis *a, float theta_raw);
void hc_off(hc_axis *a);

/* One control cycle. i_meas is the current reading in amps: the motor
 * current in the closing frame (HC_I_SIGNED), or a magnitude (the other kinds,
 * see hc_current_kind). Returns the duty (closing frame). */
float hc_step(hc_axis *a, const hc_params *p, float theta_raw, float i_meas, hc_current_kind i_kind, float volts,
              float dt);

/* Commands. Each returns NULL, or why it was refused. */
const char *hc_hold(hc_axis *a); /* stop moving: a grip keeps gripping, tracking freezes its target */
const char *hc_move(hc_axis *a, const hc_params *p, float goal);
const char *hc_torque(hc_axis *a, float tau);
const char *hc_open(hc_axis *a);
const char *hc_home(hc_axis *a);
const char *hc_cal(hc_axis *a, const hc_params *p);
/* Close until contact, then grip (grip); again while gripping: grip_max. */
const char *hc_grab(hc_axis *a, const hc_params *p);
const char *hc_release(hc_axis *a, const hc_params *p);
/* Close at speed (rad/s) until the finger stalls: the mechanical closed stop, or anything in the
 * way. Until it moves steadily, tau* is capped at cap (N*m); after that at push (N*m) above the
 * torque closing has taken so far (springs and friction grow along the stroke), so only something
 * that stops it makes it stall: still for stall_time (s) while pushing at the cap. Then it holds
 * there and reports HC_EV_STOP (found_at; find_limited if the cap had reached the motor's limit,
 * k * min(i_max, i_hard), so it may not be a stop at all). After travel (rad) without one, HC_EV_NO_STOP.
 * Needs home (0 = open: the open-side wall); the closed limit doesn't apply meanwhile. */
const char *hc_find(hc_axis *a, const hc_params *p, float speed, float cap, float push, float travel,
                    float stall_time);
/* Follow goal (rad) in HC_TRACK; call again whenever it changes. A grip with
 * grip_imp continues from its target, so the force doesn't drop. */
const char *hc_track(hc_axis *a, const hc_params *p, float goal);
/* The elbow drives the finger: closure 0 (arm straight) .. 1 (fully bent). Needs home and a closed
 * limit. Before contact the finger tracks closure x theta_max (HC_TRACK: closing no faster than
 * approach_speed, opening at track_speed) and watches for contact as a grab does: a stall, the
 * finger falling behind more than in free motion, or the target far ahead. On contact it grips
 * (HC_GRIP), and the grip follows the bend: grip with the arm where it was at the contact (bend_at:
 * the arm usually bends faster than the finger closes, so a bend done before the touch asks nothing
 * more), more only as it bends on past that, grip_max fully bent (hc_elbow_grip()). Straightened
 * HC_ELBOW_LET_GO below the contact point, or fully straight, it lets go (HC_EV_LET_GO) and tracks
 * again from where the finger is. Past HC_EV_LOST (a soft object gave way, or it went) the grip
 * goes on, the grip wall stops the finger, until the arm straightens. A grab's grip is taken over
 * the same way, from the bend at the takeover. Call it with every new closure. */
#define HC_ELBOW_LET_GO 0.05f
const char *hc_elbow(hc_axis *a, const hc_params *p, float closure);
/* The grip (N*m) hc_elbow asks for the present contact with the arm at closure. */
float hc_elbow_grip(const hc_axis *a, const hc_params *p, float closure);
void hc_set_zero(hc_axis *a, float theta_raw, int homed); /* theta_raw is 0 from now on */

/* Spring baseline at theta; blend -1 opening, 0 holding, +1 closing. 0 without a table. */
float hc_baseline(const hc_table *t, float theta, float blend);
/* Torque beyond the holding baseline (on the object, if gripping), from the measured current. */
float hc_external(const hc_axis *a, const hc_params *p);
unsigned hc_take_events(hc_axis *a);
const char *hc_mode_name(hc_mode m);

#ifdef __cplusplus
}
#endif
#endif
