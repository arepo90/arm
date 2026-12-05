// Delivery 2 as one impedance law, with the hand's inputs: env del2 (../teensy README section 9).
// Three ST3215 servos in open-loop PWM mode (mode 2), driven from here through lib/handctl:
//
//   tau* = K (theta_d - theta) + B (w_d - w) + spring baseline  ->  current loop  ->  duty
//
// Every motion is that law around a different target theta_d: ramps (move, poses, open, close),
// the elbow's angle (hall input, HC_TRACK), or for the grip a target grip/grip_k past the contact
// point (grip_imp). The force on an object follows from where the target is and how stiff the
// object is; nothing switches to a torque mode.
//
// Timing: the control cycle (read the three servos, run lib/handctl, one SYNC_WRITE of the duties)
// runs in a timer interrupt at 500 Hz, so nothing in loop() can delay it: not a voice network run
// (~19 ms), not an e-ink packet (~2 ms of I2C), not USB. loop() does USB, the screen, the voice,
// the hall sensor and the EMG decisions. What both use (servo state, settings, the bus) loop()
// touches only inside control_lock(), which masks the control interrupt and nothing above it (USB
// and DMA keep running): the PIT interrupt at NVIC priority PRIO_CONTROL, and BASEPRI (board.h).
//
// Inputs, besides USB commands (../teensy/scripts/del2.py) and the same commands from a phone (the
// companion app over Bluetooth, through the display's ESP32: the phone link, hand_link.h):
//   voice  lib/kws, vocabulary `commands`: "computer" wakes it for ~3 s, then open, close or point
//          acts; "hold" and "stop" act without the wake word, and keep the hand as it is until
//          another command, whatever the elbow does
//   EMG    a clench (the ADC input's level above emg_clench) toggles the hand closed (grab) / open (release)
//   hall   a TMAG5273 on I2C: the more the elbow bends, the more the whole hand closes, and a finger
//          that meets an object grips it harder the further the elbow bends (lib/handctl hc_elbow)
// Voice, EMG and hall act only on servos already under Teensy control; they never turn torque on.
//
// Without the PC (autostart 1, tension < 0: the finger springs can't back-drive the gearbox, so the
// hand is assumed open at power-up): each servo with a saved direction takes its position as open,
// closes slowly with the torque capped until it stalls at the mechanical closed stop (closed limit
// = there minus a margin, checked against the saved one), calibrates the springs if it has no
// table, and opens again under motor control. `homeall` does the same on command; voice "stop" or
// an EMG clench aborts it. `park` opens the hand and then turns torque off, for the next start.
//
// Hardware: servos on TX4 (pin 17, half-duplex, 1 Mbps); e-ink display (its ESP32) on I2C bus 4
// (pins 24/25); I2S mic SCK 21, WS 20, SD 8; hall sensor on I2C bus 4 too (HALL_BUS); EMG on A14 (pin
// 38, ADC2). Safety as the torque env (../teensy/src/torque/): zero duty right after a reset, a servo found
// in PWM mode put in its own hold, runaway stop, watchdog, the servos' own 1.5 A cut-off as the
// backstop.

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "audio.h"
#include "board.h"
#include "eeprom.h"
#include "epd_link.h"
#include "gfx.h"
#include "fonts/FreeSansBold12pt7b.h"
#include "hand_link.h"
#include "handctl.h"
#include "handin.h"
#include "i2c.h"
#include "kws.h"
#include "servo_bus.h"
#include "usb_serial.h"

#if !defined(KWS_WAKE_CLASS) || KWS_WAKE_CLASS < 0
#error "del2 needs the commands vocabulary (a wake word: lib/kws/kws_labels.h)"
#endif

#define PI 3.1415926535897932384626433832795  // as Arduino.h: the float constants below round from double
#define LEN(a) (sizeof(a) / sizeof((a)[0]))

// ---- Settings ---------------------------------------------------------------
#define VERSION "1"
#define COUNT 3
static const uint8_t IDS[COUNT] = {1, 2, 3};
#define COUNTS_PER_TURN 4096
#define RAD_PER_COUNT ((float)(2 * PI / COUNTS_PER_TURN))
#define DEG ((float)(PI / 180))
#define HOLD_SPEED 800        // servo's own hold: counts/s
#define HOLD_ACCELERATION 10  // x100 counts/s^2
#define NATIVE_LIMIT 30000
#define CURRENT_LIMIT_MA 1500  // servo's own cut-off (backstop)
#define TRIP_DELAY 10          // x10 ms
#define MA_PER_UNIT 6.5f       // register 69
#define STATUS_MS 100
#define RETRY_MS 1000       // how often to look for offline servos
#define MAX_MISSES 5        // failed reads in a row before "offline"
#define TORQUE_CHECK_MS 100  // read torque-enable of one active servo this often
#define WATCHDOG_MS 100      // 0 = off
#define ISR_ALIVE_MS 50      // loop() feeds the watchdog only if the control ran this recently...
#define LOOP_ALIVE_MS 1000   // ...and the control interrupt only if loop() ran this recently

// Poses (USB `pose`), in degrees from open per servo; NAN leaves that servo where it is. `pose
// <name> ...` sets them from the PC and `save` keeps them; these are the values after `defaults`.
// The voice's "point" doesn't use them (act_point()), and has no "rest" since 2026-11-28.
#define POSES 2
static const char *const POSE_NAMES[POSES] = {"point", "rest"};
static const float POSE_DEFAULTS[POSES][COUNT] = {
    {NAN, NAN, NAN},  // point
    {NAN, NAN, NAN},  // rest
};

// Hall sensor and EMG.
#ifndef HALL_BUS
#define HALL_BUS I2C_BUS4  // as wired: with the display (pins 24/25, other address); I2C_BUS1 is pins 18/19
#endif
#define HALL_PINS (HALL_BUS == I2C_BUS4 ? "24/25" : "18/19")
#define HALL_MS 10         // reading period
#define HALL_RETRY_MS 2000
#define HALL_PICKUP 0.05f  // the elbow takes over when it matches the hand within this, or (after a
                           // command) when the arm is this close to fully straight / fully bent
// The elbow's field, |B| in mT, with the arm straight and fully bent (the testbed's hall panel
// shows |B|): the defaults of hall_open and hall_closed (0: not calibrated). Saved ones win (`hall
// open`, `hall closed` or `set`, then `save`). (test/main builds with 0: its simulated magnet has
// its own field.)
#ifndef HALL_OPEN_MT
#define HALL_OPEN_MT 1.5f    // the final magnet, 2026-11-25 (data/hall/): at rest 1.1-1.4 mT
#define HALL_CLOSED_MT 20.0f // the user's choice; full bends reach 20-32 mT; hall_gamma 0.5 (saved) evens it out
#endif
#define EMG_PIN 38         // A14, read as adc_read(ADC_PIN38) (pin 14 until 2026-11-27)

// Servo supply. Plugging in the Teensy's USB alone can wake the servos with too little voltage to
// move the hand: autostart (and homeall) wait until every servo that answers reads this much,
// steadily for POWER_SETTLE_MS.
#define MIN_SERVO_VOLTS10 70  // 7.0 V, in register 62's 0.1 V units
#define POWER_SETTLE_MS 500

// Screen.
#define FRAME_MS 2000          // regular frame every 2 s...
#define MIN_FRAME_MS 1000      // ...and one sooner on an event, this long after the last one
#define PACKET_MS 4            // one display packet (~2 ms of I2C) at most this often (and ESP_GAP_US apart)
#define FULL_REFRESH_EVERY 60  // frames; a full refresh clears ghosting
#define SCREEN_ROTATION 1      // upside down from the hand env's 3: as the panel is mounted (2026-11-11)
#define LINK_RETRIES 2         // per packet, then the frame is dropped

// ---- STS memory table (README section 8) ------------------------------------
enum {
  REG_RESPONSE_LEVEL = 8,
  REG_MIN_ANGLE = 9,
  REG_MAX_ANGLE = 11,
  REG_PHASE = 18,
  REG_UNLOAD = 19,
  REG_PROTECT_CURRENT = 28,
  REG_RESOLUTION = 30,
  REG_MODE = 33,
  REG_PROTECT_TIME = 38,
  REG_TORQUE_ENABLE = 40,
  REG_ACCELERATION = 41,  // then goal position (42), time (44), speed (46): SCServo's WritePosEx
  REG_PWM = 44,           // mode 2: duty, 0..1000 in 0.1 %, bit 10 = direction
  REG_TORQUE_LIMIT = 48,
  REG_LOCK = 55,
  REG_POSITION = 56,
  REG_VOLTAGE = 62,
  REG_TEMPERATURE = 63,
  REG_ALARM = 65,
  REG_CURRENT = 69,
};
enum { MODE_POSITION = 0, MODE_PWM = 2 };
enum { BLOCK_START = REG_POSITION, BLOCK_LEN = 71 - BLOCK_START };
#define ALARM_OVERLOAD (0x08 | 0x20)  // overcurrent, overload

// EEPROM settings checked when a servo connects, as in the torque env: the mode is switched in RAM
// only (lock stays 1).
typedef struct {
  uint8_t reg, size;
  uint16_t wanted, mask;
} Setting;
static const Setting SERVO_SETTINGS[] = {
    {REG_MIN_ANGLE, 2, 0, 0xFFFF},
    {REG_MAX_ANGLE, 2, 0, 0xFFFF},
    {REG_PHASE, 1, 0x10, 0x10},
    {REG_RESOLUTION, 1, 1, 0xFF},
    {REG_PROTECT_CURRENT, 2, CURRENT_LIMIT_MA * 2 / 13, 0xFFFF},
    {REG_PROTECT_TIME, 1, TRIP_DELAY, 0xFF},
    {REG_UNLOAD, 1, 0x08, 0x08},
};

// ---- Settings kept in EEPROM ------------------------------------------------
// The same layout as the Arduino build's (same members, same order, same types), so settings it
// saved load here and the other way round.
typedef struct {
  hc_params params;
  float duty_sign;       // +1: positive duty raises the position counts (bench report, Conventions)
  float current_sign;    // +1 / -1: register 69's sign follows / opposes the duty; 0: magnitude only
  float current_supply;  // 1: register 69 is supply current, about |duty| x motor current (ST3215)
  float rate_hz;
  int8_t dir[COUNT];        // +1: the position counts rise when this servo closes; 0 = not set
  float theta_max[COUNT];   // closed limit, rad from open
  hc_table table[COUNT];
  float pose[POSES][COUNT];  // rad from open; NAN = this servo stays
  float in_voice, in_emg, in_hall;  // inputs on (1) / off (0); floats so `set` treats them like the rest
  float autostart;  // at boot, servos with a saved direction come under control: 1 homeall, 2 quick (here is open)
  float voice_threshold;
  hi_hall_params hall;
  hi_emg_params emg;
  // homeall (and autostart): find the closed stop.
  float home_speed, home_tau, home_travel, home_stall;  // rad/s, N*m (cap until it moves), rad (no saved limit), s
  float home_push;       // the stop: this much above the torque closing has taken, N*m
  float home_margin;     // closed limit = the stop minus this, rad
  float home_tolerance;  // the stop may come this much before the saved one, rad; earlier is refused
                         // (later is fine: the saved one may have been something in the way)
  float home_cal;        // 0 never, 1 if there is no spring table, 2 always
} Settings;
typedef struct {
  uint32_t magic;
  uint16_t version, size;
  Settings settings;
  uint32_t crc;
} Stored;
#define MAGIC 0x44454C32  // "DEL2"
#define LAYOUT 3          // 2: homeall settings; 3: home_push

// Padding only after dir (to align theta_max); 752 bytes in all with layout 3, as the Arduino build
// (arm-none-eabi-g++ on its definition).
_Static_assert(offsetof(Settings, dir) == sizeof(hc_params) + 4 * sizeof(float), "Settings layout");
_Static_assert(offsetof(Settings, theta_max) == offsetof(Settings, dir) + 4, "Settings layout");
_Static_assert(offsetof(Settings, hall) == offsetof(Settings, theta_max) + COUNT * sizeof(float) +
                                              COUNT * sizeof(hc_table) + (POSES * COUNT + 5) * sizeof(float),
               "Settings layout");
_Static_assert(sizeof(Settings) == offsetof(Settings, hall) + sizeof(hi_hall_params) + sizeof(hi_emg_params) +
                                       8 * sizeof(float),
               "Settings layout");
// The EMG settings in the earlier detector's 10 slots (2026-11-28): env_tau, hold and refractory
// where they were, clench and relax in its ratio's and min_rise's.
_Static_assert(sizeof(hi_emg_params) == 10 * sizeof(float) && offsetof(hi_emg_params, env_tau) == 1 * sizeof(float) &&
                   offsetof(hi_emg_params, clench) == 4 * sizeof(float) &&
                   offsetof(hi_emg_params, relax) == 5 * sizeof(float) &&
                   offsetof(hi_emg_params, hold) == 6 * sizeof(float) &&
                   offsetof(hi_emg_params, refractory) == 8 * sizeof(float),
               "EMG settings layout");
_Static_assert(sizeof(Stored) == 8 + sizeof(Settings) + 4, "Stored layout");
_Static_assert(LAYOUT != 3 || sizeof(Stored) == 752, "layout 3 is 752 bytes: a changed Settings needs a LAYOUT");

static Settings settings;
static hc_params *const P = &settings.params;

// Each servo's encoder angle with the finger open (0..4095 counts, one turn; -1 none), set by a
// homeall that finished and by zero, kept by save in a record of its own at OPEN_ADDR (the settings
// record keeps the Arduino build's layout). The encoder is absolute within a turn and every stroke
// is shorter than one, so after a power cycle the angle alone says where the finger is (quick
// start: open_theta()). Since 2026-11-28.
#define OPEN_ADDR 1024
#define OPEN_MAGIC 0x4F50454E  // "OPEN"
#define OPEN_SLACK (10 * DEG)  // quick start: how far outside its stroke the encoder may put a finger
#define OPEN_NEAR (2 * DEG)    // closer to open than this, quick start doesn't move it
typedef struct {
  uint32_t magic;
  int16_t angle[COUNT];
  uint16_t unused;
  uint32_t crc;  // of angle
} OpenRecord;
_Static_assert(sizeof(OpenRecord) == 16 && OPEN_ADDR >= sizeof(Stored), "OpenRecord layout");
static int16_t open_angle[COUNT];

static void default_settings(void) {
  memset(&settings, 0, sizeof settings);
  for (int i = 0; i < COUNT; ++i) open_angle[i] = -1;
  hc_default_params(P);
  // As measured on servo 1, 2026-10-30 (README section 10); the three are the same model.
  settings.duty_sign = -1;
  settings.current_sign = 0;
  settings.current_supply = 1;
  settings.rate_hz = 500;
  // One impedance law: the grip is a target past the contact point. The hold integral is kept
  // about as large as the gearbox's static friction, which is what it is there for: a pose that
  // ends on an object then squeezes at most that much extra.
  P->grip_imp = 1;
  P->imp_i_max = 0.2f;
  for (int p = 0; p < POSES; ++p) {
    for (int i = 0; i < COUNT; ++i) settings.pose[p][i] = POSE_DEFAULTS[p][i] * DEG;
  }
  settings.in_voice = 1;
  settings.in_emg = 0;
  settings.in_hall = 0;
  settings.autostart = 0;
  settings.voice_threshold = 0.7f;
  hi_hall_default_params(&settings.hall);
  if (HALL_OPEN_MT > 0 && HALL_CLOSED_MT > 0) {
    settings.hall.b_open = HALL_OPEN_MT;
    settings.hall.b_closed = HALL_CLOSED_MT;
  }
  hi_emg_default_params(&settings.emg);
  settings.home_speed = 20 * DEG;
  settings.home_tau = 0.6f;
  settings.home_push = 0.2f;
  settings.home_travel = 360 * DEG;
  settings.home_stall = 0.2f;
  settings.home_margin = 3 * DEG;
  settings.home_tolerance = 15 * DEG;
  settings.home_cal = 1;
}

// ---- Servos -----------------------------------------------------------------
enum { LINK_OFFLINE, LINK_IDLE, LINK_ACTIVE };  // idle: position mode (holding or free)
static const char *const LINK_NAMES[] = {"offline", "idle", "active"};

// What the control interrupt did that loop() reports.
enum { NOTE_OFFLINE = 1, NOTE_RELEASED = 2 };

// homeall, per servo: wait for its turn (one finger at a time), find the closed stop, calibrate
// (maybe), open; or, refused, go back to where it started.
enum { HOMING_NO, HOMING_WAITING, HOMING_FINDING, HOMING_CALIBRATING, HOMING_OPENING, HOMING_RETURNING };

typedef struct {
  uint8_t id, index;
  uint8_t link;  // LINK_*
  bool acks_writes;
  bool reported_failure;
  uint8_t misses;
  uint32_t retry_at;
  bool tracking;
  int32_t native, unwrapped;  // position as reported, and tracked across turns
  int32_t current_raw;        // register 69, signed, 6.5 mA units
  uint8_t voltage, temperature, alarm;
  int16_t duty;  // native duty last written
  hc_axis ax;
  unsigned events;  // lib/handctl events not yet reported
  uint8_t notes;    // NOTE_* not yet reported
  uint8_t released_alarm, released_temp;
  int32_t released_ma;
  uint8_t homing;    // HOMING_*
  bool check_hand;   // homeall refused the stop it found: someone must look at the hand
  bool parking;      // park: torque off once it is open
  bool cal_waiting;  // cal queued behind another finger's sweep
  bool auto_pending; // autostart: waiting for this servo (and the supply)
  bool fresh;        // homeall fresh: don't compare the stop with the saved limit
  char home_note[200];  // homeall's last word on this servo, for a console that connects later
} Servo;

static Servo servos[COUNT];
static bool host_connected = false;
static volatile uint32_t isr_ms = 0, loop_ms = 0;  // when each last ran (watchdog)
static uint32_t last_cycle_us = 0, cycle_count = 0;
static volatile uint32_t overruns = 0, max_cycle_us = 0;
static uint32_t dropped = 0;
static uint32_t last_status = 0, last_torque_check = 0;
static int torque_check_next = 0;
static uint32_t log_every = 0;  // cycles per L line, 0 = off
static bool from_eeprom = false;
static uint8_t found_in_pwm = 0;  // servos found in PWM mode when they connected (bit per servo)
static char line[160];
static size_t line_len = 0;
static bool line_overflow = false;

static float dir_of(const Servo *s) { return settings.dir[s->index] ? settings.dir[s->index] : 1; }
static float theta_raw(const Servo *s) { return dir_of(s) * s->unwrapped * RAD_PER_COUNT; }
// A position in counts as the encoder's angle within one turn, 0..4095 (unwrapped and native
// positions differ by whole turns).
static int angle_of(int32_t counts) { return (int)(counts & (COUNTS_PER_TURN - 1)); }
// The encoder angle where the servo's axis has its 0 (open, once homed).
static int zero_angle(const Servo *s) { return angle_of(lroundf(s->ax.zero / (dir_of(s) * RAD_PER_COUNT))); }
// Where the finger is by its encoder angle and its open angle, rad from open: the part of the turn
// the stroke doesn't use is split between before open and past the closed limit. NAN without an
// open angle.
static float open_theta(const Servo *s) {
  const int open = open_angle[s->index];
  if (open < 0) return NAN;
  const float from_open = angle_of((int32_t)dir_of(s) * (s->native - open)) * RAD_PER_COUNT;  // 0 .. a turn
  return from_open > s->ax.theta_max + (2 * PI - s->ax.theta_max) / 2 ? from_open - 2 * PI : from_open;
}
static uint32_t period_us(void) { return (uint32_t)(1e6f / settings.rate_hz + 0.5f); }
static int32_t sign_magnitude(uint16_t value, uint16_t sign_bit) {
  const int32_t magnitude = value & (sign_bit - 1);
  return value & sign_bit ? -magnitude : magnitude;
}

// ---- USB output: never blocks -----------------------------------------------
// A line that doesn't fit in the USB buffers right now is dropped and counted (rather than waiting
// for a host that isn't reading). loop() only: never from the control interrupt.
static void send(const char *text, size_t n) {
  if (!host_connected) return;
  if (usb_serial_write_room() < (int)n) {
    ++dropped;
    return;
  }
  usb_serial_write(text, (int)n);
}

// say() also writes to the phone while one is connected (the phone link, below): its lines wait in
// a ring until the link sends them; a line that doesn't fit is dropped and counted. S, L and CAL
// lines (send()) stay on USB. say_to picks where say() writes.
enum { TO_USB = 1, TO_PHONE = 2 };
static uint8_t say_to = TO_USB | TO_PHONE;
static bool phone = false;  // the display's ESP32 says a phone is connected
#define PHONE_TEXT 2048     // bytes, a power of 2
static char phone_text[PHONE_TEXT];
static uint32_t phone_text_head = 0, phone_text_tail = 0, phone_text_dropped = 0;

static void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *format, ...) {
  char b[320];
  va_list args;
  va_start(args, format);
  int n = vsnprintf(b, sizeof b - 1, format, args);
  va_end(args);
  if (n < 0) return;
  if (n > (int)sizeof b - 2) n = sizeof b - 2;
  b[n++] = '\n';
  if (say_to & TO_USB) send(b, n);
  if (!(say_to & TO_PHONE) || !phone) return;
  if (PHONE_TEXT - (phone_text_head - phone_text_tail) < (uint32_t)n) {
    ++phone_text_dropped;
    return;
  }
  for (int i = 0; i < n; ++i) phone_text[phone_text_head++ % PHONE_TEXT] = b[i];
}

// ---- Bus (control interrupt, or loop() inside a control lock) ---------------
// Servos with response level 0 never acknowledge writes; don't wait for it.
static bool write_reg(const Servo *s, uint8_t reg, uint16_t value, uint8_t size) {
  const int ok = size == 1 ? servo_write_byte(s->id, reg, (uint8_t)value, s->acks_writes)
                           : servo_write_word(s->id, reg, value, s->acks_writes);
  return ok == 1;
}

static int read_reg(const Servo *s, uint8_t reg, uint8_t size) {
  return size == 1 ? servo_read_byte(s->id, reg) : servo_read_word(s->id, reg);
}

// The servo's own position hold: acceleration, goal (sign-magnitude, bit 15), time 0, speed.
static bool write_goal(const Servo *s, int32_t goal) {
  if (goal > NATIVE_LIMIT || goal < -NATIVE_LIMIT) return false;
  const uint16_t g = goal < 0 ? (uint16_t)-goal | 0x8000 : (uint16_t)goal;
  const uint8_t b[7] = {HOLD_ACCELERATION, g & 0xFF, g >> 8, 0, 0, HOLD_SPEED & 0xFF, HOLD_SPEED >> 8};
  return servo_write(s->id, REG_ACCELERATION, b, 7, s->acks_writes) == 1;
}

static uint16_t encode_duty(int32_t duty) { return duty < 0 ? (uint16_t)-duty | 0x400 : (uint16_t)duty; }

// Zero duty to all three in one broadcast: the first thing main() does (a servo left in PWM mode by
// a reset stops right away), and the last before the bootloader takes over (on_bootloader()).
static void send_zero_duties(void) {
  static const uint8_t zero[2 * COUNT];
  servo_sync_write(IDS, COUNT, REG_PWM, zero, 2);
}

static bool bus_ready;  // the servo bus is set up (main())
void on_bootloader(void) {
  if (!bus_ready) return;
  delay_us(1000);  // a reply or packet the interrupt we're in cut into is over
  send_zero_duties();
  send_zero_duties();  // the first may only complete a packet that was cut short
}

// One READ of registers 56..70. Positions are unwrapped by the shortest step, so it works whether
// the servo reports multi-turn or single-turn positions.
static bool read_feedback(Servo *s) {
  uint8_t b[BLOCK_LEN];
  if (servo_read(s->id, BLOCK_START, b, BLOCK_LEN) != BLOCK_LEN) return false;
#define BYTE_AT(reg) b[(reg) - BLOCK_START]
#define WORD_AT(reg) (uint16_t)(BYTE_AT(reg) | BYTE_AT((reg) + 1) << 8)
  const int32_t reading = sign_magnitude(WORD_AT(REG_POSITION), 0x8000);
  if (!s->tracking) {
    s->unwrapped = reading;
    s->tracking = true;
  } else {
    int32_t step = (reading - s->native) & (COUNTS_PER_TURN - 1);
    if (step >= COUNTS_PER_TURN / 2) step -= COUNTS_PER_TURN;
    s->unwrapped += step;
  }
  s->native = reading;
  s->current_raw = sign_magnitude(WORD_AT(REG_CURRENT), 0x8000);
  s->voltage = BYTE_AT(REG_VOLTAGE);
  s->temperature = BYTE_AT(REG_TEMPERATURE);
  s->alarm = BYTE_AT(REG_ALARM);
#undef BYTE_AT
#undef WORD_AT
  s->ax.theta = theta_raw(s) - s->ax.zero;
  return true;
}

// The current reading in amps, and what kind it is (see the torque env).
static float current_amps(const Servo *s, hc_current_kind *kind) {
  const float amps = s->current_raw * MA_PER_UNIT * 1e-3f;
  *kind = settings.current_supply ? HC_I_SUPPLY : settings.current_sign ? HC_I_SIGNED : HC_I_MAGNITUDE;
  if (*kind != HC_I_SIGNED) return fabsf(amps);
  return dir_of(s) * settings.duty_sign * settings.current_sign * amps;
}

// Checks the EEPROM settings and saves the ones that differ, torque off.
static bool configure(Servo *s) {
  int values[LEN(SERVO_SETTINGS)];
  bool needed = false;
  for (size_t i = 0; i < LEN(SERVO_SETTINGS); ++i) {
    values[i] = read_reg(s, SERVO_SETTINGS[i].reg, SERVO_SETTINGS[i].size);
    if (values[i] < 0) return false;
    needed |= (values[i] & SERVO_SETTINGS[i].mask) != SERVO_SETTINGS[i].wanted;
  }
  if (needed) {
    say("# M%u: saving settings to its EEPROM (torque off briefly)", s->id);
    write_reg(s, REG_TORQUE_ENABLE, 0, 1);
    write_reg(s, REG_LOCK, 0, 1);
    for (size_t i = 0; i < LEN(SERVO_SETTINGS); ++i) {
      const Setting *c = &SERVO_SETTINGS[i];
      if ((values[i] & c->mask) == c->wanted) continue;
      write_reg(s, c->reg, (values[i] & ~c->mask) | c->wanted, c->size);
      delay_ms(10);
      watchdog_feed();
    }
  }
  if (read_reg(s, REG_LOCK, 1) != 1) write_reg(s, REG_LOCK, 1, 1);  // mode changes must not persist
  for (size_t i = 0; i < LEN(SERVO_SETTINGS); ++i) {
    const Setting *c = &SERVO_SETTINGS[i];
    const int v = read_reg(s, c->reg, c->size);
    if (v < 0 || (v & c->mask) != c->wanted) return false;
  }
  return read_reg(s, REG_LOCK, 1) == 1;
}

// The servo's own position hold, where it is (mode 0). The goal is written before and after
// enabling: these servos can ignore a goal written in another state.
static void own_hold(Servo *s) {
  hc_off(&s->ax);
  s->duty = 0;
  write_reg(s, REG_PWM, 0, 2);
  write_goal(s, s->native);
  write_reg(s, REG_MODE, MODE_POSITION, 1);
  write_reg(s, REG_TORQUE_ENABLE, 1, 1);
  write_goal(s, s->native);
  if (s->link == LINK_ACTIVE) s->link = LINK_IDLE;
}

// Torque off, back in position mode.
static void free_servo(Servo *s) {
  hc_off(&s->ax);
  s->duty = 0;
  write_reg(s, REG_PWM, 0, 2);
  write_reg(s, REG_TORQUE_ENABLE, 0, 1);
  write_reg(s, REG_MODE, MODE_POSITION, 1);
  if (s->link == LINK_ACTIVE) s->link = LINK_IDLE;
}

// Teensy control: PWM mode at zero duty, holding where it is.
static const char *activate(Servo *s) {
  if (s->link == LINK_ACTIVE) return NULL;
  if (s->link == LINK_OFFLINE) return "offline";
  if (!settings.dir[s->index]) return "closing direction not set (dir)";
  if (!read_feedback(s)) return "no answer";
  write_reg(s, REG_PWM, 0, 2);  // in position mode this is the move time; 0 is harmless
  write_reg(s, REG_MODE, MODE_PWM, 1);
  write_reg(s, REG_TORQUE_ENABLE, 1, 1);
  s->duty = 0;
  hc_activate(&s->ax, theta_raw(s));
  s->link = LINK_ACTIVE;
  return NULL;
}

// Brings a servo online, idle. A servo still in PWM mode (the Teensy reset during a run) gets zero
// duty, then its own position hold.
static bool connect(Servo *s) {
  const int level = servo_read_byte(s->id, REG_RESPONSE_LEVEL);
  if (level < 0) return false;
  s->acks_writes = level != 0;
  const bool was_pwm = servo_read_byte(s->id, REG_MODE) == MODE_PWM;
  if (was_pwm) write_reg(s, REG_PWM, 0, 2);
  if (!configure(s)) {
    say("# M%u: its settings could not be verified; not using it", s->id);
    return false;
  }
  write_reg(s, REG_TORQUE_LIMIT, 1000, 2);  // the teleop may have left it lowered
  s->tracking = false;
  if (!read_feedback(s)) return false;
  s->link = LINK_IDLE;
  s->misses = 0;
  if (was_pwm) {
    own_hold(s);
    found_in_pwm |= 1 << s->index;
  }
  hc_init(&s->ax);
  s->ax.theta_max = settings.theta_max[s->index];
  s->ax.table = settings.table[s->index];
  hc_set_zero(&s->ax, theta_raw(s), 0);
  // Here, until the next feedback read (hc_init cleared it, so hc_set_zero's shift doesn't apply).
  s->ax.theta = 0;
  say("# M%u online (%u.%u V, %u C)%s; not homed", s->id, s->voltage / 10, s->voltage % 10, s->temperature,
      was_pwm ? ", was in PWM mode: now holding by itself" : "");
  return true;
}

// ---- Control cycle (the control interrupt) ----------------------------------
static hi_emg emg;  // runs while the input is read (in_emg, or the phone graphs it); level 0 otherwise
static volatile uint32_t emg_clenches = 0;  // counted here, acted on by loop()
// The clench line for the S line, 'T' and 'G': 0 while not calibrated.
static float emg_threshold(void) { return hi_emg_calibrated(&settings.emg) ? settings.emg.clench : 0; }
// The raw EMG readings while the phone link asks for them ('G'): a ring from here to loop().
#define EMG_RAW 64  // readings, a power of 2
static volatile bool emg_raw_wanted = false;
static uint16_t emg_raw[EMG_RAW];
static volatile uint32_t emg_raw_head = 0;
// The servos' supply for the screen, summed every cycle in which a servo answers: the highest
// voltage (they share the supply; 0.1 V) and the total supply current (register 69 units).
static uint32_t supply_v10 = 0, supply_raw = 0, supply_samples = 0;

// Log records, from the interrupt to loop() (one producer, one consumer).
typedef struct {
  int8_t mode;
  uint8_t valid;
  int32_t reg_ma;
  float theta, ref, omega, i_meas, i_ref, duty, tau;
} LogServo;
typedef struct {
  uint32_t t;
  LogServo s[COUNT];
} LogRecord;
#define LOG_RING 64
static LogRecord log_ring[LOG_RING];
static volatile uint32_t log_head = 0, log_tail = 0, log_lost = 0;

static void push_log(uint32_t now) {
  if (log_head - log_tail >= LOG_RING) {
    ++log_lost;
    return;
  }
  LogRecord *r = &log_ring[log_head % LOG_RING];
  r->t = now;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    LogServo *l = &r->s[s->index];
    l->mode = s->link == LINK_OFFLINE ? -1 : (int8_t)a->mode;
    l->valid = a->i_valid;
    l->reg_ma = lroundf(s->current_raw * MA_PER_UNIT);
    l->theta = a->theta;
    l->ref = a->ref;
    l->omega = a->omega;
    l->i_meas = a->i_meas;
    l->i_ref = a->i_ref;
    l->duty = a->duty;
    l->tau = a->tau;
  }
  __asm__ volatile("" ::: "memory");  // the record is complete before loop() can see it
  log_head = log_head + 1;
}

static void go_offline(Servo *s, uint32_t now) {
  hc_off(&s->ax);
  s->duty = 0;
  s->link = LINK_OFFLINE;
  s->tracking = false;
  s->retry_at = now + RETRY_MS;
  s->notes |= NOTE_OFFLINE;
}

// A servo releases torque by itself on overcurrent or overload (the alarm says which). Torque off
// without an alarm means it lost power and came back.
static void check_torque(Servo *s) {
  const int on = read_reg(s, REG_TORQUE_ENABLE, 1);
  if (on != 0) return;
  free_servo(s);
  if (!(s->alarm & ALARM_OVERLOAD)) s->ax.homed = 0;
  s->released_alarm = s->alarm;
  s->released_temp = s->temperature;
  s->released_ma = lroundf(s->current_raw * MA_PER_UNIT);
  s->notes |= NOTE_RELEASED;
}

// The buzz (2026-11-28, the user's start-up and low-battery feedback): the servos can't beep (a
// duty changed faster than a few hundred Hz doesn't reach the motor evenly: a 1 kHz square turned
// them up to 7 deg in 0.3 s, test/hw/tone.c), but a BUZZ_HZ square of +-BUZZ_DUTY on top of the
// control's duty is felt as a short vibration and leaves the fingers within 0.3 deg. loop() turns
// it on and off (update_buzz()); only servos under Teensy control buzz.
// 2026-11-30: of a series held to the hand the user chose the lowest and strongest, 42 Hz at 30 %
// (125 Hz at 25 % went unnoticed at start-up).
#define BUZZ_HZ 42  // the half period in whole control cycles: 41.7 Hz at 500 Hz
#ifndef BUZZ_DUTY
#define BUZZ_DUTY 300  // permille; test/main builds with 0, so the comparisons stay byte-identical
#endif
#define BUZZ_MAX 300  // permille: more, and at 8 V the motor current would pass the servo's 1.5 A cut-off
static volatile bool buzz_on = false;
static volatile uint16_t buzz_hz = BUZZ_HZ, buzz_duty = BUZZ_DUTY;  // the pattern playing (buzz())
static uint32_t buzz_cycles = 0;  // control cycles into the square wave

// The square's half period in control cycles for hz (the frequency it gives: rate / 2 / that).
static uint32_t buzz_half(float hz) { return (uint32_t)fmaxf(1, lroundf(settings.rate_hz / (2 * hz))); }

static void write_duties(void) {
  uint8_t ids[COUNT], data[2 * COUNT];
  uint8_t n = 0;
  int32_t buzz = 0;
  if (buzz_on && BUZZ_DUTY) {
    buzz = buzz_cycles++ / buzz_half(buzz_hz) % 2 ? -(int32_t)buzz_duty : buzz_duty;
  } else {
    buzz_cycles = 0;
  }
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link == LINK_IDLE) continue;  // in position mode, register 44 is the move time
    int32_t duty = s->duty;
    if (buzz && s->link == LINK_ACTIVE) {
      const int32_t max = lroundf(P->duty_max * 1000);
      duty = duty + buzz > max ? max : duty + buzz < -max ? -max : duty + buzz;
    }
    const uint16_t raw = encode_duty(duty);
    ids[n] = s->id;
    data[2 * n] = raw & 0xFF;
    data[2 * n + 1] = raw >> 8;
    ++n;
  }
  if (n) servo_sync_write(ids, n, REG_PWM, data, 2);
}

static void cycle(uint32_t now, float dt) {
  uint8_t top = 0;
  uint32_t raw = 0;
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link == LINK_OFFLINE) continue;
    if (read_feedback(s)) {
      s->misses = 0;
    } else if (++s->misses >= MAX_MISSES) {
      go_offline(s, millis());
      continue;
    }
    if (s->voltage > top) top = s->voltage;
    raw += abs(s->current_raw);
  }
  if (top) {
    supply_v10 += top;
    supply_raw += raw;
    ++supply_samples;
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link != LINK_ACTIVE || s->misses) continue;  // a missed read keeps the last duty
    hc_current_kind kind;
    const float i = current_amps(s, &kind);
    const float u = hc_step(&s->ax, P, theta_raw(s), i, kind, s->voltage * 0.1f, dt);
    int32_t d = lroundf(u * 1000 * settings.duty_sign * dir_of(s));
    s->duty = d > 1000 ? 1000 : d < -1000 ? -1000 : d;
  }
  write_duties();
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    const unsigned events = hc_take_events(&s->ax);
    if (events & HC_EV_RUNAWAY) own_hold(s);
    s->events |= events;
  }
  if (log_every && cycle_count % log_every == 0) push_log(now);
  ++cycle_count;
  // Torque release: right away on an alarm, otherwise one servo every 100 ms.
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link == LINK_ACTIVE && s->alarm) check_torque(s);
  }
  if (millis() - last_torque_check >= TORQUE_CHECK_MS) {
    last_torque_check = millis();
    for (int k = 0; k < COUNT; ++k) {
      Servo *s = &servos[torque_check_next];
      torque_check_next = (torque_check_next + 1) % COUNT;
      if (s->link == LINK_ACTIVE) {
        check_torque(s);
        break;
      }
    }
  }
  // EMG: sampled here, at the control rate, so the samples are evenly spaced.
  if (settings.in_emg || emg_raw_wanted) {
    const uint16_t x = adc_read(ADC_PIN38);
    if (emg_raw_wanted) {
      emg_raw[emg_raw_head % EMG_RAW] = x;
      emg_raw_head = emg_raw_head + 1;
    }
    if (hi_emg_step(&emg, &settings.emg, x, dt) && settings.in_emg) emg_clenches = emg_clenches + 1;
  } else if (emg.init) {
    memset(&emg, 0, sizeof emg);  // not read: level 0 (the next reading starts it again)
  }
}

static void control_isr(void) {
  const uint32_t now = micros();
  const uint32_t period = period_us();
  const float dt = last_cycle_us ? (now - last_cycle_us) * 1e-6f : period * 1e-6f;
  if (last_cycle_us && now - last_cycle_us > period + period / 2) overruns = overruns + 1;  // a tick was missed
  last_cycle_us = now;
  cycle(now, dt);
  const uint32_t took = micros() - now;
  if (took > max_cycle_us) max_cycle_us = took;
  isr_ms = millis();
  if (millis() - loop_ms < LOOP_ALIVE_MS) watchdog_feed();
}

// ---- Settings: names, EEPROM ------------------------------------------------
enum { KIND_FLOAT, KIND_INTEGER, KIND_SIGN, KIND_SIGN_OR_ZERO };
typedef struct {
  const char *name;
  float *value;  // internal units
  float scale;   // shown = internal * scale
  const char *unit;
  float lo, hi;  // shown units
  uint8_t kind;  // KIND_*
} Param;
#define TO_DEG ((float)(180 / PI))
static const Param PARAMS[] = {
    {"k", &settings.params.k, 1, "N*m/A", 0.05f, 5, KIND_FLOAT},
    {"r", &settings.params.r, 1, "ohm", 0.2f, 20, KIND_FLOAT},
    {"ke", &settings.params.ke, 1, "V*s/rad", 0.05f, 10, KIND_FLOAT},
    {"i_kp", &settings.params.i_kp, 1, "duty/A", 0, 2, KIND_FLOAT},
    {"i_ki", &settings.params.i_ki, 1, "duty/(A*s)", 0, 200, KIND_FLOAT},
    // Motor current, not what register 69 reads: at a stall the servo's own 1.5 A cut-off (on the
    // supply current, |duty| x this) trips near 2.5 A. The hand's stiff springs may need it.
    {"i_max", &settings.params.i_max, 1, "A", 0.1f, 2.4f, KIND_FLOAT},
    {"i_min_duty", &settings.params.i_min_duty, 100, "%", 1, 50, KIND_FLOAT},
    {"i_lag", &settings.params.i_lag, 1000, "ms", 0, 50, KIND_FLOAT},
    {"i_hard", &settings.params.i_hard, 1, "A", 0.1f, 2.5f, KIND_FLOAT},
    {"duty_max", &settings.params.duty_max, 100, "%", 5, 100, KIND_FLOAT},
    {"vel_tau", &settings.params.vel_tau, 1000, "ms", 0, 100, KIND_FLOAT},
    {"imp_k", &settings.params.imp_k, 1, "N*m/rad", 0, 20, KIND_FLOAT},
    {"imp_b", &settings.params.imp_b, 1, "N*m*s/rad", 0, 5, KIND_FLOAT},
    {"imp_ki", &settings.params.imp_ki, 1, "N*m/(rad*s)", 0, 50, KIND_FLOAT},
    {"imp_i_max", &settings.params.imp_i_max, 1, "N*m", 0, 1.5f, KIND_FLOAT},
    {"imp_deadband", &settings.params.imp_deadband, TO_DEG, "deg", 0, 10, KIND_FLOAT},
    {"accel", &settings.params.accel, TO_DEG, "deg/s^2", 10, 5000, KIND_FLOAT},
    {"move_speed", &settings.params.move_speed, TO_DEG, "deg/s", 1, 250, KIND_FLOAT},
    {"open_speed", &settings.params.open_speed, TO_DEG, "deg/s", 1, 250, KIND_FLOAT},
    {"track_speed", &settings.params.track_speed, TO_DEG, "deg/s", 1, 400, KIND_FLOAT},
    {"tension", &settings.params.tension, 1, "N*m", -0.5f, 0.3f, KIND_FLOAT},
    {"wall_k", &settings.params.wall_k, 1, "N*m/rad", 0, 50, KIND_FLOAT},
    {"wall_b", &settings.params.wall_b, 1, "N*m*s/rad", 0, 5, KIND_FLOAT},
    {"wall_min", &settings.params.wall_min, TO_DEG, "deg", -45, 0, KIND_FLOAT},
    {"approach_speed", &settings.params.approach_speed, TO_DEG, "deg/s", 1, 200, KIND_FLOAT},
    {"stall_frac", &settings.params.stall_frac, 1, "", 0, 1, KIND_FLOAT},
    {"stall_time", &settings.params.stall_time, 1000, "ms", 0, 2000, KIND_FLOAT},
    {"contact_tau", &settings.params.contact_tau, 1, "N*m", 0, 2, KIND_FLOAT},
    {"contact_time", &settings.params.contact_time, 1000, "ms", 0, 2000, KIND_FLOAT},
    {"contact_err", &settings.params.contact_err, TO_DEG, "deg", 0, 90, KIND_FLOAT},
    {"grip", &settings.params.grip, 1, "N*m", 0, 1.5f, KIND_FLOAT},
    {"grip_imp", &settings.params.grip_imp, 1, "", 0, 1, KIND_INTEGER},
    {"grip_k", &settings.params.grip_k, 1, "N*m/rad", 0.05f, 20, KIND_FLOAT},
    {"grip_rate", &settings.params.grip_rate, 1, "N*m/s", 0.01f, 20, KIND_FLOAT},
    {"grip_max", &settings.params.grip_max, 1, "N*m", 0, 1.5f, KIND_FLOAT},
    {"torque_b", &settings.params.torque_b, 1, "N*m*s/rad", 0, 5, KIND_FLOAT},
    {"grip_wall", &settings.params.grip_wall, TO_DEG, "deg", 0, 180, KIND_FLOAT},
    {"slip", &settings.params.slip, TO_DEG, "deg", 0, 45, KIND_FLOAT},
    {"slip_step", &settings.params.slip_step, 1, "N*m", 0, 0.5f, KIND_FLOAT},
    {"still_band", &settings.params.still_band, TO_DEG, "deg", 0.05f, 10, KIND_FLOAT},
    {"still_time", &settings.params.still_time, 1000, "ms", 50, 5000, KIND_FLOAT},
    {"cal_speed", &settings.params.cal_speed, TO_DEG, "deg/s", 1, 90, KIND_FLOAT},
    {"runaway_speed", &settings.params.runaway_speed, TO_DEG, "deg/s", 30, 1000, KIND_FLOAT},
    {"runaway_time", &settings.params.runaway_time, 1000, "ms", 5, 1000, KIND_FLOAT},
    {"duty_sign", &settings.duty_sign, 1, "", -1, 1, KIND_SIGN},
    {"current_sign", &settings.current_sign, 1, "", -1, 1, KIND_SIGN_OR_ZERO},
    {"current_supply", &settings.current_supply, 1, "", 0, 1, KIND_INTEGER},
    {"rate", &settings.rate_hz, 1, "Hz", 100, 1000, KIND_INTEGER},
    {"in_voice", &settings.in_voice, 1, "", 0, 1, KIND_INTEGER},
    {"in_emg", &settings.in_emg, 1, "", 0, 1, KIND_INTEGER},
    {"in_hall", &settings.in_hall, 1, "", 0, 1, KIND_INTEGER},
    {"autostart", &settings.autostart, 1, "", 0, 2, KIND_INTEGER},  // 2: quick start, no sweep
    {"voice_threshold", &settings.voice_threshold, 1, "", 0.3f, 0.95f, KIND_FLOAT},
    {"hall_open", &settings.hall.b_open, 1, "mT", 0, 300, KIND_FLOAT},
    {"hall_closed", &settings.hall.b_closed, 1, "mT", 0, 300, KIND_FLOAT},
    {"hall_tau", &settings.hall.tau, 1000, "ms", 0, 500, KIND_FLOAT},
    {"hall_gamma", &settings.hall.gamma, 1, "", 0.2f, 5, KIND_FLOAT},
    {"hall_dead", &settings.hall.dead, 100, "%", 0, 45, KIND_FLOAT},
    {"emg_clench", &settings.emg.clench, 1, "counts", 0, 4095, KIND_FLOAT},  // not calibrated unless above emg_relax
    {"emg_relax", &settings.emg.relax, 1, "counts", 0, 4095, KIND_FLOAT},
    {"emg_hold", &settings.emg.hold, 1000, "ms", 0, 500, KIND_FLOAT},
    {"emg_refractory", &settings.emg.refractory, 1000, "ms", 100, 5000, KIND_FLOAT},
    {"emg_env_tau", &settings.emg.env_tau, 1000, "ms", 5, 500, KIND_FLOAT},
    {"home_speed", &settings.home_speed, TO_DEG, "deg/s", 2, 90, KIND_FLOAT},
    {"home_tau", &settings.home_tau, 1, "N*m", 0.05f, 1.2f, KIND_FLOAT},
    {"home_push", &settings.home_push, 1, "N*m", 0.06f, 0.8f, KIND_FLOAT},
    {"home_travel", &settings.home_travel, TO_DEG, "deg", 10, 3600, KIND_FLOAT},
    {"home_stall", &settings.home_stall, 1000, "ms", 50, 2000, KIND_FLOAT},
    {"home_margin", &settings.home_margin, TO_DEG, "deg", 0, 30, KIND_FLOAT},
    {"home_tolerance", &settings.home_tolerance, TO_DEG, "deg", 1, 180, KIND_FLOAT},
    {"home_cal", &settings.home_cal, 1, "", 0, 2, KIND_INTEGER},  // 1: only without a table covering the stroke
};

static const Param *find_param(const char *name) {
  for (size_t i = 0; i < LEN(PARAMS); ++i) {
    if (!strcmp(PARAMS[i].name, name)) return &PARAMS[i];
  }
  return NULL;
}

static void print_param(const Param *p) { say("P %s %g %s", p->name, (double)(*p->value * p->scale), p->unit); }

static uint32_t crc32(const uint8_t *data, size_t n) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) crc = crc >> 1 ^ (0xEDB88320 & -(crc & 1));
  }
  return ~crc;
}

static bool load_settings(void) {
  static Stored stored;
  eeprom_read(0, &stored, sizeof stored);
  if (stored.magic != MAGIC || stored.version != LAYOUT || stored.size != sizeof(Stored) ||
      stored.crc != crc32((const uint8_t *)&stored.settings, sizeof stored.settings)) {
    return false;
  }
  settings = stored.settings;
  // EMG lines that aren't a calibration (e.g. the earlier detector's ratio 3 and min_rise 20 in
  // their slots) read as none.
  if (!hi_emg_calibrated(&settings.emg)) settings.emg.clench = settings.emg.relax = 0;
  // The open angles: none unless their record is whole.
  static OpenRecord open;
  eeprom_read(OPEN_ADDR, &open, sizeof open);
  const bool open_ok = open.magic == OPEN_MAGIC && open.crc == crc32((const uint8_t *)open.angle, sizeof open.angle);
  for (int i = 0; i < COUNT; ++i)
    open_angle[i] = open_ok && open.angle[i] >= 0 && open.angle[i] < COUNTS_PER_TURN ? open.angle[i] : -1;
  return true;
}

static bool watchdog_on;  // (the watchdog section below)

static void save_settings(void) {
  static Stored stored;
  stored.magic = MAGIC;
  stored.version = LAYOUT;
  stored.size = sizeof(Stored);
  stored.settings = settings;
  stored.crc = crc32((const uint8_t *)&stored.settings, sizeof stored.settings);
  static OpenRecord open;
  open.magic = OPEN_MAGIC;
  memcpy(open.angle, open_angle, sizeof open.angle);
  open.unused = 0;
  open.crc = crc32((const uint8_t *)open.angle, sizeof open.angle);
  // Nothing feeds the watchdog meanwhile (the control interrupt is held off), and erasing a flash
  // sector keeps interrupts off for 45 ms, up to 400: a reset then would lose the saved settings.
  if (watchdog_on) watchdog_start(1000);
  eeprom_write(0, &stored, sizeof stored);
  eeprom_write(OPEN_ADDR, &open, sizeof open);
  if (watchdog_on) watchdog_start(WATCHDOG_MS);
}

// ---- Watchdog (board.c: RTWDOG / WDOG3, 32 kHz clock) -----------------------
static bool watchdog_on = false;

static void start_watchdog(void) {
  if (!WATCHDOG_MS) return;
  watchdog_on = watchdog_start(WATCHDOG_MS);
}

// ---- Events from the control interrupt --------------------------------------
static void print_table(const Servo *s) {
  const hc_table *t = &settings.table[s->index];
  char b[400];
  int n = snprintf(b, sizeof b, "CAL %u %ld close", s->id, lroundf(t->span / DEG * 100));
  for (int i = 0; i < HC_TABLE_N; ++i) n += snprintf(b + n, sizeof b - n, " %ld", lroundf(t->close[i] * 1000));
  n += snprintf(b + n, sizeof b - n, " open");
  for (int i = 0; i < HC_TABLE_N; ++i) n += snprintf(b + n, sizeof b - n, " %ld", lroundf(t->open[i] * 1000));
  b[n++] = '\n';
  send(b, n);
}

static void request_frame(void);
static void homing_step(Servo *s, unsigned events);

// Reports what the control interrupt left for loop(). Inside a control lock.
static void report_events(Servo *s) {
  const unsigned events = s->events;
  const uint8_t notes = s->notes;
  s->events = 0;
  s->notes = 0;
  if (!events && !notes) return;
  request_frame();
  const hc_axis *a = &s->ax;
  if (notes & NOTE_OFFLINE) say("# M%u stopped answering; home it again when it is back", s->id);
  if (notes & NOTE_RELEASED) {
    say("# M%u released torque by itself (alarm 0x%02X, %ld mA, %u C)%s", s->id, s->released_alarm,
        (long)s->released_ma, s->released_temp, a->homed ? "; enable or grab to resume" : "; home it again");
  }
  if (events & HC_EV_HOMED) {
    if (fabsf(a->start) >= 1 * DEG) {
      say("# M%u homed after opening %.0f deg: open is 0", s->id, fabsf(a->start) / DEG);
    } else {
      say("# M%u homed, but it didn't move: here is 0. If it isn't open, the load can't back-drive the "
          "gearbox: open it another way, zero, and set tension negative (README section 9)", s->id);
    }
  }
  if ((events & HC_EV_CONTACT) && a->elbow) {
    say("# M%u contact at %.1f deg, elbow at %ld %%; grip now %.2f N*m, up to %.2f with the elbow fully bent", s->id,
        a->contact_at / DEG, lroundf(a->elbow_now * 100), fminf(hc_elbow_grip(a, P, a->elbow_now), P->grip_max),
        fminf(hc_elbow_grip(a, P, 1), P->grip_max));
  } else if (events & HC_EV_CONTACT) {
    say("# M%u contact at %.1f deg; gripping %.2f N*m: target %.1f deg", s->id, a->contact_at / DEG, P->grip,
        (a->contact_at + (P->grip_imp > 0 ? P->grip / fmaxf(P->grip_k, 0.05f) : 0)) / DEG);
  }
  if (events & HC_EV_LET_GO)
    say("# M%u let go: the elbow straightened to %ld %% (the contact was at %ld %% of the stroke)", s->id,
        lroundf(a->elbow_now * 100), lroundf(a->elbow_at * 100));
  if (events & HC_EV_NO_CONTACT)
    say("# M%u reached its closed limit (%.1f deg) without contact; holding there", s->id, a->theta_max / DEG);
  if (events & HC_EV_LOST)  // the grip goes on
    say("# M%u closed %.0f deg past the contact point (%s); stops at %.1f deg", s->id, (a->theta - a->contact_at) / DEG,
        a->elbow ? "soft, or gone? it keeps gripping until the elbow straightens" : "object gone?",
        fminf(a->wall, P->grip_imp > 0 ? a->ref : a->wall) / DEG);
  if (events & HC_EV_SLIP) say("# M%u crept: grip now %.2f N*m", s->id, fminf(P->grip + a->boost, P->grip_max));
  if (events & HC_EV_OPENED) {
    if (a->theta > 5 * DEG) {
      say("# M%u release done, but it is still at %.0f deg: the load can't back-drive the gearbox. "
          "set tension -0.15 lets the motor unwind it", s->id, a->theta / DEG);
    } else {
      say("# M%u open", s->id);
    }
  }
  if (events & HC_EV_CAL_FAILED) say("# M%u calibration failed: too few steady samples (did it move?)", s->id);
  if (events & HC_EV_CAL_DONE) {
    settings.table[s->index] = a->table;
    say("# M%u calibrated; save to keep it", s->id);
    if (a->cal_measured[0] < HC_TABLE_N || a->cal_measured[1] < HC_TABLE_N)  // M1 at cal_speed 15, 2026-11-27
      say("# M%u calibration: %d of %d points measured closing, %d opening; the rest are straight lines: the finger "
          "didn't move steadily there (sticking? try a higher cal_speed, or check the tendon)",
          s->id, a->cal_measured[0], HC_TABLE_N, a->cal_measured[1]);
    print_table(s);
  }
  if (events & HC_EV_RUNAWAY) {
    say("# M%u moved faster than %.0f deg/s: stopped, holding by itself. Check dir and duty_sign.", s->id,
        P->runaway_speed / DEG);
    s->homing = HOMING_NO;
    s->parking = false;
  }
  if (notes) {
    s->homing = HOMING_NO;
    s->parking = false;
  }
  homing_step(s, events);
}

// L <t_us> then per servo: mode (-1 offline),deg x100,ramp/target deg x100,deg/s x10, motor mA
// (measured, or the model's when the reading says nothing),ref mA,duty x10 (0.1 %),torque mN*m,
// register 69 mA,1 if the reading was used. As the torque env, so scripts/torque.py plots it.
static void drain_log(void) {
  while (log_tail != log_head) {
    __asm__ volatile("" ::: "memory");  // read the record only after seeing it published
    const LogRecord *r = &log_ring[log_tail % LOG_RING];
    char b[400];
    int n = snprintf(b, sizeof b, "L %lu", (unsigned long)r->t);
    for (int i = 0; i < COUNT; ++i) {
      const LogServo *l = &r->s[i];
      n += snprintf(b + n, sizeof b - n, " %d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d", l->mode,
                    lroundf(l->theta / DEG * 100), lroundf(l->ref / DEG * 100), lroundf(l->omega / DEG * 10),
                    lroundf(l->i_meas * 1000), lroundf(l->i_ref * 1000), lroundf(l->duty * 1000),
                    lroundf(l->tau * 1000), (long)l->reg_ma, l->valid);
    }
    b[n++] = '\n';
    __asm__ volatile("" ::: "memory");
    log_tail = log_tail + 1;
    send(b, n);
  }
}

// ---- Inputs: voice, EMG, hall -----------------------------------------------
enum { FROM_USB, FROM_VOICE, FROM_EMG, FROM_HALL, FROM_PHONE };
static const char *const SOURCE_NAMES[] = {"usb", "voice", "emg", "hall", "phone"};

// Microphone: both I2S channels, summed (the mic's L/R pin may float).
static kws_stream_t stream;
static kws_detector_t detector;
static kws_wake_t wake;
static float window[KWS_NFRAMES * KWS_NMEL];
static float probs[KWS_NCLASSES];
static int since_infer = 0;
static const char *heard = NULL;  // last command word, for the screen
static uint8_t heard_word = HL_NONE, heard_count = 0;  // its class, and words heard so far (the phone's)
static uint32_t last_infer_cycles = 0, max_infer_cycles = 0;
static uint64_t busy_cycles = 0;
static uint32_t load_start = 0;
static float load_pct = 0;
// The phone link's streams (below): after each network run, each new log-mel frame, each hall reading.
static void phone_voice(void);
static void phone_frame(void);
static void phone_field(const float b[3]);

static hi_tmag tmag;
static hi_hall hall;
static float hall_xyz[3];  // the last reading, mT (hall xyz)
static bool hall_present = false, hall_reported = false, hall_following = false;
static bool hall_armed = false;  // the elbow was straight since another input moved the hand
static uint8_t hall_misses = 0;
static uint32_t hall_last_ms = 0, hall_retry_at = 0;
static float hall_last_diff = 0;
static float hall_fake = -1;  // hall fake <percent>: this closure instead of the sensor's (testing); -1 off
// What the elbow waits for before it takes the hand back from another input (voice first of all),
// once that input's motion is done: after an open, the arm fully straight; after a close or
// anything else, fully bent. Meet (when the elbow input is turned on or recalibrated): straightened,
// then where it meets the hand. Held (voice "hold" or "stop", USB hold or stop): never, whatever the
// arm does; only another command that moves the hand ends it (and sets its own wait).
enum { WAIT_MEET, WAIT_BENT, WAIT_STRAIGHT, WAIT_HELD };
static uint8_t hall_wait = WAIT_MEET;
static uint32_t emg_seen = 0;

static float us_of(uint32_t c) { return c / (F_CPU / 1e6f); }

// Where a servo is headed: the target in the impedance modes, else where it is.
static float aim_of(const hc_axis *a) {
  switch (a->mode) {
    case HC_HOLD: case HC_TRACK: case HC_APPROACH: case HC_RELEASE: case HC_CAL:
      return a->ref;
    case HC_GRIP:
      return P->grip_imp > 0 ? a->ref : a->theta;
    default:
      return a->theta;
  }
}

static bool can_track(const Servo *s) {
  return s->link == LINK_ACTIVE && s->ax.homed && s->ax.theta_max > 0 && s->homing == HOMING_NO;
}

static bool any_homing(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->homing != HOMING_NO) return true;
  }
  return false;
}

// A finger sweeping its stroke: finding its stop, calibrating, or opening / going back after.
// Only one at a time, so the fingers can't meet on the way (they did, on the hand, 2026-11-04).
static bool sweeping(const Servo *s) {
  return (s->homing != HOMING_NO && s->homing != HOMING_WAITING) ||
         (s->link == LINK_ACTIVE && (s->ax.mode == HC_FIND || s->ax.mode == HC_CAL));
}

static bool any_sweeping(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (sweeping(s)) return true;
  }
  return false;
}

// say(), and keep it as the servo's homeall note: printed again when a console connects, so the
// outcome of a homeall at power-up (no PC there) can still be read.
static void home_say(Servo *s, const char *format, ...) __attribute__((format(printf, 2, 3)));
static void home_say(Servo *s, const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(s->home_note, sizeof s->home_note, format, args);
  va_end(args);
  say("# %s", s->home_note);
}

// Voice "stop", an EMG clench or a USB command that moves the hand: the sequence stops, the
// servo holds where it is. Before its stop was found, the open position isn't confirmed: not homed.
static void abort_homing(const char *by) {
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    s->parking = s->cal_waiting = false;
    if (s->auto_pending) {
      s->auto_pending = false;
      say("# M%u: autostart cancelled (%s)", s->id, by);
    }
    if (s->homing == HOMING_NO) continue;
    if (s->homing == HOMING_WAITING || s->homing == HOMING_FINDING) s->ax.homed = 0;
    s->homing = HOMING_NO;
    if (s->link == LINK_ACTIVE) hc_hold(&s->ax);
    home_say(s, "M%u: homeall stopped (%s); holding here%s", s->id, by, s->ax.homed ? "" : ", not homed");
  }
}

// homeall for one servo. The finger springs can't back-drive the gearbox, so the hand is assumed
// open: here becomes 0, and the servo waits there (only tension) for its turn: sweep_next() starts
// one finger at a time. Inside a control lock.
static const char *start_homing(Servo *s) {
  if (s->link == LINK_OFFLINE) return "offline";
  if (s->homing != HOMING_NO) return "already running homeall";
  if (!settings.dir[s->index]) return "closing direction not set (dir)";
  if (P->tension >= 0) return "needs tension < 0: the springs can't open the hand, the motor must (set tension -0.15)";
  if (s->voltage < MIN_SERVO_VOLTS10) return "the servo supply is low (main power off?)";
  const char *why = activate(s);
  if (why) return why;
  hc_set_zero(&s->ax, theta_raw(s), 1);
  hc_open(&s->ax);
  s->homing = HOMING_WAITING;
  s->check_hand = s->parking = s->cal_waiting = false;
  s->home_note[0] = '\0';
  return NULL;
}

// Starts the next waiting finger, homeall before cal, once no finger is sweeping. Every loop() pass.
// Inside a control lock.
static void sweep_next(void) {
  if (any_sweeping()) return;
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->homing != HOMING_WAITING) continue;
    // As far as home_travel, saved limit or not: a stop later than the saved one is adopted (the
    // saved one was then something in the way: on the hand, another finger, 2026-11-04).
    const char *why = hc_find(&s->ax, P, settings.home_speed, settings.home_tau, settings.home_push,
                              settings.home_travel, settings.home_stall);
    if (why) {
      s->homing = HOMING_NO;
      s->ax.homed = 0;
      home_say(s, "M%u: homeall: %s", s->id, why);
      continue;
    }
    s->homing = HOMING_FINDING;
    return;
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!s->cal_waiting) continue;
    s->cal_waiting = false;
    const char *why = s->link == LINK_ACTIVE ? hc_cal(&s->ax, P) : "not under Teensy control";
    if (why) {
      say("# M%u: cal: %s", s->id, why);
      continue;
    }
    say("# M%u: calibrating (one finger at a time)", s->id);
    return;
  }
}

// The next step after each event of the sequence. Inside a control lock.
static void homing_step(Servo *s, unsigned events) {
  hc_axis *a = &s->ax;
  if (s->homing == HOMING_FINDING && (events & (HC_EV_STOP | HC_EV_NO_STOP))) {
    const float saved = settings.theta_max[s->index], limit = a->found_at - settings.home_margin;
    const char *why = NULL;
    char text[200];
    if (events & HC_EV_NO_STOP) {
      snprintf(text, sizeof text, "no closed stop within %.0f deg (home_travel): a tendon off its pulley?",
               a->goal / DEG);  // it started at 0
      why = text;
    } else if (a->find_limited) {
      snprintf(text, sizeof text, "stalled at %.0f deg at the torque limit (%.2f N*m): it may not be the stop (set i_max, i_hard higher: up to 2.4, 2.5 A)",
               a->found_at / DEG, P->k * fminf(P->i_max, P->i_hard));
      why = text;
    } else if (saved > 0 && !s->fresh && limit < saved - settings.home_tolerance) {
      snprintf(text, sizeof text, "stopped at %.0f deg, much before its saved limit %.0f: the hand wasn't open, or something is in it",
               a->found_at / DEG, saved / DEG);
      why = text;
    } else if (limit < 10 * DEG) {
      snprintf(text, sizeof text, "stopped at %.0f deg: too short a stroke (was the hand open?)", a->found_at / DEG);
      why = text;
    }
    if (why) {
      // Back to where it started (the next finger may need the room), then it waits there.
      s->homing = HOMING_RETURNING;
      s->check_hand = true;
      a->homed = 0;
      hc_release(a, P);
      home_say(s, "M%u: %s. Not adopted, not homed; back to where it started", s->id, why);
      return;
    }
    settings.theta_max[s->index] = a->theta_max = limit;
    if (s->fresh && saved > 0) {
      home_say(s, "M%u: closed stop at %.1f deg; closed limit %.1f deg (fresh; was %.1f); save to keep it", s->id,
               a->found_at / DEG, limit / DEG, saved / DEG);
    } else if (saved > 0 && limit > saved + settings.home_tolerance) {
      home_say(s, "M%u: closed stop at %.1f deg; closed limit %.1f deg, longer than the saved %.1f (was something in the way then?); save to keep it",
               s->id, a->found_at / DEG, limit / DEG, saved / DEG);
    } else if (saved > 0) {
      home_say(s, "M%u: closed stop at %.1f deg; closed limit %.1f deg (saved %.1f)", s->id, a->found_at / DEG,
               limit / DEG, saved / DEG);
    } else {
      home_say(s, "M%u: closed stop at %.1f deg; closed limit %.1f deg (save to keep it)", s->id, a->found_at / DEG,
               limit / DEG);
    }
    // Calibrate if there is no spring table, or it stops well short of the stroke.
    const bool table_short = a->table.span <= 0 || a->table.span < limit - settings.home_tolerance;
    if (settings.home_cal >= 2 || (settings.home_cal >= 1 && table_short)) {
      hc_cal(a, P);
      s->homing = HOMING_CALIBRATING;
      say("# M%u: calibrating the spring baseline (~%.0f s)", s->id, 3 * limit / P->cal_speed + 1);
    } else {
      hc_release(a, P);
      s->homing = HOMING_OPENING;
    }
  } else if (s->homing == HOMING_CALIBRATING && (events & (HC_EV_CAL_DONE | HC_EV_CAL_FAILED))) {
    hc_release(a, P);
    s->homing = HOMING_OPENING;
  } else if (s->homing == HOMING_OPENING && (events & HC_EV_OPENED)) {
    s->homing = HOMING_NO;
    if (s->ax.homed) open_angle[s->index] = zero_angle(s);  // the open it started from (save keeps it)
    char note[sizeof s->home_note];
    snprintf(note, sizeof note, "%s", s->home_note);
    home_say(s, "%s; ready", note[0] ? note : "homeall");
  } else if (s->homing == HOMING_RETURNING && (events & HC_EV_OPENED)) {
    s->homing = HOMING_NO;
  }
  if (s->parking && (events & HC_EV_OPENED)) {
    s->parking = false;
    free_servo(s);
    say("# M%u parked: open, torque off", s->id);
  }
}

// After the last finger: say so (in loop(), once).
static bool homing_was_running = false;
static void homing_done(void) {
  const bool running = any_homing();
  if (homing_was_running && !running) {
    say("# homeall: done");
    request_frame();
  }
  homing_was_running = running;
}

// Another input moved the hand: the elbow lets go. It takes the hand back once that motion is done
// and the arm matches (follow_elbow()): after an open, fully straight; after a hold or stop, never
// (another command first); after anything else, fully bent. It ends a hold.
static void pause_hall(int from, uint8_t wait) {
  if (from == FROM_HALL) return;
  hall_armed = false;
  hall_wait = wait;
  if (!hall_following) return;
  hall_following = false;
  if (wait == WAIT_HELD)
    say("# hall: paused (%s took over); the hand stays until another command, whatever the elbow does",
        SOURCE_NAMES[from]);
  else if (wait == WAIT_STRAIGHT)
    say("# hall: paused (%s took over); straighten the elbow fully once the hand has opened, then it follows again",
        SOURCE_NAMES[from]);
  else
    say("# hall: paused (%s took over); bend the elbow fully once the hand has stopped, then it follows again",
        SOURCE_NAMES[from]);
}

// Another input's motion still running: closing (approach), opening (release), or a move or pose
// on its way.
static bool hand_moving(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    if (s->link == LINK_ACTIVE && (a->mode == HC_APPROACH || a->mode == HC_RELEASE ||
                                   (a->mode == HC_HOLD && (a->ref != a->goal || a->ref_v != 0))))
      return true;
  }
  return false;
}

// Buzz patterns (write_duties()): on, off, on, ... ms. Two when the hand is up after power-up, three
// shorter ones when the battery reaches 0 %.
static const uint16_t BUZZ_STARTUP[] = {500, 200, 500};
static const uint16_t BUZZ_LOW[] = {300, 150, 300, 150, 300};
static const uint16_t *buzz_pattern = NULL;
static size_t buzz_len = 0, buzz_step = 0;
static uint32_t buzz_at = 0;  // millis() of the step's start
static uint32_t startup_buzz_at = 0;  // millis() + 1 of the start-up buzz; 0 none: said again on connect

static void buzz(const uint16_t *pattern, size_t len, float hz, int permille, const char *why) {
  buzz_pattern = pattern;
  buzz_len = len;
  buzz_step = 0;
  buzz_at = millis();
  buzz_hz = (uint16_t)hz;
  buzz_duty = (uint16_t)(permille > BUZZ_MAX ? BUZZ_MAX : permille);
  buzz_on = true;
  say("# buzz: %s", why);
}

static void update_buzz(uint32_t ms) {
  if (!buzz_pattern) return;
  while (buzz_step < buzz_len && ms - buzz_at >= buzz_pattern[buzz_step]) buzz_at += buzz_pattern[buzz_step++];
  if (buzz_step < buzz_len) {
    buzz_on = buzz_step % 2 == 0;
  } else {
    buzz_pattern = NULL;
    buzz_on = false;
  }
}

// After power-up with autostart, once nothing is pending or homing, a servo is under control and the
// hand is still (quick start's opening done): the start-up buzz, STARTUP_BUZZ_MS later (right at
// power-up, the user's hand is still on the switch). Not after the first 5 minutes.
#define STARTUP_BUZZ_MS 2000
static void startup_buzz(uint32_t ms) {
  static bool done = false;
  static uint32_t up_at = 0;  // millis() + 1 when the hand was up
  if (done || !settings.autostart || ms > 300000) return;
  if (!up_at) {
    bool any = false;
    for (const Servo *s = servos; s < servos + COUNT; ++s) {
      if (s->auto_pending || s->homing != HOMING_NO) return;
      any |= s->link == LINK_ACTIVE;
    }
    if (!any || hand_moving()) return;
    up_at = ms + 1;
  }
  if (ms + 1 - up_at < STARTUP_BUZZ_MS) return;
  done = true;
  startup_buzz_at = ms + 1;
  buzz(BUZZ_STARTUP, LEN(BUZZ_STARTUP), BUZZ_HZ, BUZZ_DUTY, "the hand is up");
}

// The actions every input shares. Inputs other than USB act only on servos already under Teensy
// control. Each reports what it did. Inside a control lock.
// While homeall runs, the inputs only stop it (hold).
static bool busy_homing(int from) {
  if (!any_homing()) return false;
  say("# %s: ignored while homeall runs (\"stop\" aborts it)", SOURCE_NAMES[from]);
  return true;
}

static void act_open(int from) {
  if (busy_homing(from)) return;
  char done[40] = "";
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link != LINK_ACTIVE || hc_release(&s->ax, P)) continue;
    snprintf(done + strlen(done), sizeof done - strlen(done), " M%u", s->id);
  }
  pause_hall(from, WAIT_STRAIGHT);
  say("# %s: open ->%s", SOURCE_NAMES[from], *done ? done : " no servo under control");
}

// Close until contact and grip (grip); a finger already gripping grips harder: grip_max.
static void act_close(int from) {
  if (busy_homing(from)) return;
  char done[40] = "", harder[40] = "";
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link != LINK_ACTIVE || s->ax.mode == HC_APPROACH) continue;
    char *list = s->ax.mode == HC_GRIP ? harder : done;
    if (hc_grab(&s->ax, P)) continue;
    snprintf(list + strlen(list), sizeof done - strlen(list), " M%u", s->id);
  }
  pause_hall(from, WAIT_BENT);
  if (*harder)
    say("# %s: close ->%s; gripping harder (%.2f N*m):%s", SOURCE_NAMES[from], *done ? done : " -", P->grip_max, harder);
  else
    say("# %s: close ->%s", SOURCE_NAMES[from], *done ? done : " nothing to close (under control, homed, max set?)");
}

// Hold and stop (voice "hold" or "stop"; an EMG clench while homeall runs): every finger holds where
// it is now (a grip keeps gripping, tracking freezes its target), and the elbow keeps out until
// another command moves the hand, whatever the arm does (since 2026-11-28).
static void act_hold(int from) {
  abort_homing(SOURCE_NAMES[from]);
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link == LINK_ACTIVE) hc_hold(&s->ax);
  }
  pause_hall(from, WAIT_HELD);
  say("# %s: hold", SOURCE_NAMES[from]);
}

static void act_pose(int from, int pose) {
  if (busy_homing(from)) return;
  char done[60] = "";
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    const float goal = settings.pose[pose][s->index];
    if (isnan(goal) || s->link != LINK_ACTIVE || hc_move(&s->ax, P, goal)) continue;
    snprintf(done + strlen(done), sizeof done - strlen(done), " M%u %.0f", s->id, goal / DEG);
  }
  pause_hall(from, WAIT_BENT);
  say("# %s: pose %s ->%s", SOURCE_NAMES[from], POSE_NAMES[pose],
      *done ? done : " nothing (pose not set, or no servo under control)");
}

// Point (voice "point"): M1 and M3 close to their closed limits (the old digits three and nine), M2
// (index and middle finger) stays where it is.
static void act_point(int from) {
  if (busy_homing(from)) return;
  pause_hall(from, WAIT_BENT);
  char done[60] = "";
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->index == 1) continue;
    if (s->link != LINK_ACTIVE || s->ax.theta_max <= 0 || !s->ax.homed) {
      say("# %s: M%u isn't under control, homed with a closed limit; ignored", SOURCE_NAMES[from], s->id);
      continue;
    }
    hc_move(&s->ax, P, s->ax.theta_max);
    snprintf(done + strlen(done), sizeof done - strlen(done), " M%u %.1f deg", s->id, s->ax.theta_max / DEG);
  }
  say("# %s: point ->%s", SOURCE_NAMES[from], *done ? done : " nothing");
}

// What a word of the commands vocabulary does (spoken after the wake word, "hold" and "stop" also
// without it; or `word` on USB). False if the word has no action: the network still knows
// "release", "rest" and the digits, but since 2026-11-28 they do nothing.
static bool act_word(const char *w, int from) {
  if (!strcmp(w, "open")) {
    act_open(from);
  } else if (!strcmp(w, "close")) {
    act_close(from);
  } else if (!strcmp(w, "point")) {
    act_point(from);
  } else if (!strcmp(w, "hold") || !strcmp(w, "stop")) {
    act_hold(from);
  } else {
    return false;
  }
  return true;
}

// LED: on while the wake word's window is open; three quick blinks after a command.
static int blinks_left = 0;
static uint32_t blink_at = 0;  // millis() of the last blink step
static void update_led(void) {
  if (blinks_left > 0) {
    if (millis() - blink_at >= 100) {
      blink_at = millis();
      --blinks_left;
      led_set(blinks_left % 2);
    }
    return;
  }
  led_set(wake.awake > 0);
}

static void infer(void) {
  const uint32_t c0 = cycles();
  kws_window(&stream, window);
  kws_classify(window, probs);
  const float snr = kws_window_peak_db(&stream) - stream.noise_db;
  float score;
  const int k = kws_detect(&detector, probs, snr, &score);
  const int event = kws_wake_step(&wake, &detector, k);
  last_infer_cycles = cycles() - c0;
  if (last_infer_cycles > max_infer_cycles) max_infer_cycles = last_infer_cycles;
  busy_cycles += last_infer_cycles;
  switch (event) {
    case KWS_EV_WAKE:
      say("# voice: %s p=%.2f snr=%.0f -> listening for %.0f s", kws_labels[k], score, snr,
          wake.window * KWS_INFER_EVERY * KWS_HOP / (float)KWS_SR);
      request_frame();
      break;
    case KWS_EV_COMMAND: {
      const char *w = kws_labels[wake.word];
      heard = w;
      heard_word = wake.word;
      ++heard_count;
      blinks_left = 6;
      blink_at = millis();
      say("# voice: %s p=%.2f snr=%.0f", w, score, snr);
      if (!settings.in_voice) {
        say("# voice: ignored (voice off: in_voice 0)");
      } else {
        const uint32_t saved = control_lock();
        if (!act_word(w, FROM_VOICE)) say("# voice: %s does nothing here", w);
        control_unlock(saved);
      }
      request_frame();
      break;
    }
    case KWS_EV_IGNORED:
      say("# voice: %s p=%.2f snr=%.0f -> ignored (say \"%s\" first)", kws_labels[wake.word], score, snr,
          kws_labels[KWS_WAKE_CLASS]);
      break;
    case KWS_EV_TIMEOUT:
      say("# voice: no command; asleep");
      request_frame();
      break;
  }
  phone_voice();
}

// Feeds the microphone blocks recorded since the last call to lib/kws, and runs the network every
// KWS_INFER_EVERY feature frames (160 ms).
static void listen(void) {
  static int16_t l[AUDIO_BLOCK], r[AUDIO_BLOCK];
  for (;;) {
    const uint32_t c0 = cycles();
    if (!audio_read(l, r)) break;
    for (int i = 0; i < AUDIO_BLOCK; i++) {
      float y;
      if (kws_push48k(&stream, (l[i] + r[i]) / 32768.0f, &y) && kws_push16k(&stream, y)) {
        ++since_infer;
        phone_frame();
      }
    }
    busy_cycles += cycles() - c0;
    if (since_infer >= KWS_INFER_EVERY) {
      since_infer = 0;
      infer();
    }
  }
  const uint32_t now = millis();
  if (now - load_start >= 1000) {
    load_pct = 100.0f * busy_cycles / ((now - load_start) * (F_CPU / 1000.0f));
    busy_cycles = 0;
    load_start = now;
  }
}

// TMAG5273 I2C transfers for lib/handin; ctx is the bus number.
static int tmag_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, int n) {
  uint8_t b[1 + 16];
  if (n > 16) return -1;
  b[0] = reg;
  memcpy(b + 1, data, n);
  return i2c_write((int)(intptr_t)ctx, addr, b, 1 + n, true) ? -1 : 0;
}

static int tmag_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, int n) {
  const int bus = (int)(intptr_t)ctx;
  if (i2c_write(bus, addr, &reg, 1, false)) return -1;  // no STOP: a repeated start, then the read
  if (i2c_read(bus, addr, data, n) != n) return -1;
  return 0;
}

// Elbow -> hand: every servo under control, homed and with a closed limit follows
// closure x its closed limit (hc_elbow: HC_TRACK) and watches for contact as a grab does; a finger
// that meets an object grips it (HC_GRIP), from grip at the bend of the contact to grip_max with the
// elbow fully bent, and lets go when the elbow straightens past that bend. The elbow takes the hand only after it
// has been straight (since it was turned on, calibrated, or another input moved the hand), and
// only where it meets the hand's position, so the hand never jumps. Inside a control lock.
static void follow_elbow(float closure) {
  bool busy = any_homing() || any_sweeping();  // homeall or cal: one finger at a time, the others wait
  for (const Servo *s = servos; s < servos + COUNT; ++s) busy |= s->cal_waiting;
  if (busy) {
    hall_following = false;
    return;
  }
  float hand = 0;
  int n = 0;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (!can_track(s)) continue;
    hand += aim_of(&s->ax) / s->ax.theta_max;
    ++n;
  }
  if (!n) {
    hall_following = false;
    return;
  }
  hand /= n;
  const float diff = closure - hand;
  if (!hall_following) {
    bool take = false;  // held: only another command ends it
    if (hall_wait == WAIT_MEET) {
      if (closure <= HALL_PICKUP && !hall_armed) {
        hall_armed = true;
        hall_last_diff = 0;  // a crossing counts only from here
      }
      take = hall_armed && (fabsf(diff) <= HALL_PICKUP || (hall_last_diff != 0 && (diff > 0) != (hall_last_diff > 0)));
    } else if (hall_wait != WAIT_HELD) {  // the other input's motion is done, and the arm is all the way there
      take = !hand_moving() &&
             (hall_wait == WAIT_BENT ? closure >= 1 - HALL_PICKUP : closure <= HALL_PICKUP);
    }
    if (take) {
      hall_following = true;
      hall_wait = WAIT_MEET;
      say("# hall: following the elbow (%.0f %%)", closure * 100);
    }
  }
  hall_last_diff = diff;
  if (!hall_following) return;
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (can_track(s)) hc_elbow(&s->ax, P, closure);
  }
}

static void update_hall(uint32_t ms) {
  if (!settings.in_hall) {
    hall_following = false;
    return;
  }
  if (hall_fake >= 0) {  // a closure from the PC instead of the sensor
    if (ms - hall_last_ms < HALL_MS) return;
    hall_last_ms = ms;
    const uint32_t saved = control_lock();
    follow_elbow(hall_fake);
    control_unlock(saved);
    return;
  }
  if (!hall_present) {
    if ((int32_t)(ms - hall_retry_at) < 0) return;
    hall_retry_at = ms + HALL_RETRY_MS;
    const int r = hi_tmag_init(&tmag);
    if (r == 0) {
      hall_present = true;
      hall_reported = false;
      hall_misses = 0;
      hi_hall_reset(&hall);
      say("# hall: TMAG5273 (x%d) found at 0x%02X%s", tmag.version, tmag.addr,
          !hi_hall_calibrated(&settings.hall) ? "; calibrate it: hall open, then hall closed" : "");
    } else if (!hall_reported) {
      hall_reported = true;
      say("# hall: no TMAG5273 at 0x%02X on pins %s (%s); retrying every %lu s", tmag.addr, HALL_PINS,
          r == -1 ? "no answer" : "something else answered", (unsigned long)(HALL_RETRY_MS / 1000));
    }
    return;
  }
  if (ms - hall_last_ms < HALL_MS) return;
  const float dt = hall_last_ms ? (ms - hall_last_ms) * 1e-3f : HALL_MS * 1e-3f;
  hall_last_ms = ms;
  float b[3];
  if (hi_tmag_read(&tmag, b)) {
    if (++hall_misses >= 5) {
      hall_present = hall_following = hall_armed = false;
      hall_retry_at = ms + HALL_RETRY_MS;
      say("# hall: the sensor stopped answering; the hand holds where it is");
      const uint32_t saved = control_lock();
      for (Servo *s = servos; s < servos + COUNT; ++s) {
        if (s->link == LINK_ACTIVE && s->ax.mode == HC_TRACK) hc_hold(&s->ax);
      }
      control_unlock(saved);
    }
    return;
  }
  hall_misses = 0;
  memcpy(hall_xyz, b, sizeof hall_xyz);
  phone_field(b);
  const float closure = hi_hall_step(&hall, &settings.hall, b, dt);
  if (closure >= 0) {
    const uint32_t saved = control_lock();
    follow_elbow(closure);
    control_unlock(saved);
  }
}

// The EMG toggle, by what the fingers do (not the last command: the elbow closes and opens the hand
// too): closed if any finger is closing, gripping, or held or following the arm past EMG_CLOSED of
// its closed limit.
#define EMG_CLOSED 0.1f
static bool hand_is_closed(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    if (s->link != LINK_ACTIVE) continue;
    if (a->mode == HC_APPROACH || a->mode == HC_GRIP) return true;
    if ((a->mode == HC_HOLD || a->mode == HC_TRACK) && a->theta_max > 0 && aim_of(a) > EMG_CLOSED * a->theta_max)
      return true;
  }
  return false;
}

static void update_emg(void) {
  const uint32_t clenches = emg_clenches;
  if (clenches == emg_seen) return;
  emg_seen = clenches;
  if (!settings.in_emg) return;
  const uint32_t saved = control_lock();
  say("# emg: clench (level %.0f, threshold %.0f)", (double)emg.s, (double)settings.emg.clench);
  if (any_homing()) act_hold(FROM_EMG);  // aborts homeall
  else if (hand_is_closed()) act_open(FROM_EMG);
  else act_close(FROM_EMG);
  request_frame();
  control_unlock(saved);
}

// ---- Screen -----------------------------------------------------------------
// The Teensy draws the picture and sends it to the display's ESP32 over I2C, as in the hand env
// (README section 6).
typedef struct {
  uint8_t frame;
  int16_t next;  // next packet to send; -1 when idle
  uint8_t flags;
  uint8_t retries;
  uint16_t since_full;
  bool answering;
  bool reported;
  uint8_t error;
} ScreenLink;
static uint8_t screen_buffer[EPD_FRAME_BYTES];  // the panel's RAM image: 250 rows of 122 (16 bytes of) pixels
static gfx_t screen;
#define INK 1
#define PAPER 0
static ScreenLink screen_link = {.next = -1};
static uint32_t last_frame = 0, last_shown = 0, last_packet = 0;  // frame started, last frame sent
static bool frame_wanted = false;

static void request_frame(void) { frame_wanted = true; }

// Writes to the display's ESP32, the e-ink packets and the phone link's: its I2C task takes each
// packet out of a 128-byte buffer and then reloads the mailbox (a read meanwhile can catch it torn),
// so writes come ESP_GAP_US apart and the mailbox is read no sooner than that after one.
#define ESP_GAP_US 2000
static uint32_t esp_written_us;  // micros() when the last write ended

static int esp_write(const uint8_t *p, size_t n) {
  const int error = i2c_write(I2C_BUS4, EPD_ADDRESS, p, n, true);
  esp_written_us = micros();
  return error;
}

static bool esp_ready(void) { return micros() - esp_written_us >= ESP_GAP_US; }

// Layout (250 x 122): a top bar with the battery, the servos' supply current and power, the hottest
// servo and the uptime; what the hand is doing, large; the elbow and the last word heard; a closure
// bar per finger. Only things that stay true for seconds: the panel shows a frame ~1-2 s late.
#define TOP_BAR 12
#define ACTION_BASE 34  // baseline of the action (12 pt font)
#define INPUTS_TOP 44   // one line of the 6 x 8 font
#define FINGERS_TOP 58
#define FINGER_ROW 21
#define BAR_X 22
#define BAR_W 186
#define MOVING_SPEED (3 * DEG)  // a finger's target moving faster than this (rad/s) is closing or opening
#define TRACK_BEHIND 0.1f       // a tracking finger this far (of its closed limit) from its target is too

static void print_at(int16_t x, int16_t y, const char *text) {
  gfx_set_cursor(&screen, x, y);
  gfx_print(&screen, text);
}

static void print_aligned(int16_t left, int16_t width, int16_t y, const char *text, bool right) {
  int16_t x1, y1;
  uint16_t w, h;
  gfx_text_bounds(&screen, text, 0, y, &x1, &y1, &w, &h);
  print_at((right ? left + width - (int16_t)w : left + (width - (int16_t)w) / 2) - x1, y, text);
}

// What the hand is doing, the most important first. Inside a control lock.
enum { DO_NO_POWER, DO_HOMING, DO_CLOSING, DO_OPENING, DO_GRIPPING, DO_CHECK_HAND, DO_HOLDING, DO_OPEN, DO_MOTORS_OFF };
static const char *const ACTION_NAMES[] = {"NO POWER", "HOMING",  "CLOSING", "OPENING",   "GRIPPING",
                                           "CHECK HAND", "HOLDING", "OPEN",  "MOTORS OFF"};
static int hand_action(void) {
  uint8_t top = 0;
  bool check = false, closed = false;
  unsigned modes = 0;  // bit per hc_mode of the servos under Teensy control
  int moving = 0;      // 1 a target closing, 2 one opening
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    if (s->link != LINK_OFFLINE && s->voltage > top) top = s->voltage;
    check |= s->check_hand;
    if (s->link != LINK_ACTIVE) continue;
    modes |= 1u << a->mode;
    if (a->mode == HC_HOLD) moving |= a->ref_v > MOVING_SPEED ? 1 : a->ref_v < -MOVING_SPEED ? 2 : 0;
    if (a->mode == HC_TRACK) {  // the elbow's noise moves the target all the time: only a finger far from it
      const float d = a->goal - a->theta, far = TRACK_BEHIND * a->theta_max;
      moving |= d > far ? 1 : d < -far ? 2 : 0;
    }
    closed |= a->homed && a->theta_max > 0 && a->theta > 0.05f * a->theta_max;
  }
  if (top < MIN_SERVO_VOLTS10) return DO_NO_POWER;
  if (any_homing() || modes & (1u << HC_FIND | 1u << HC_HOME | 1u << HC_CAL)) return DO_HOMING;
  if (modes & 1u << HC_APPROACH || moving & 1) return DO_CLOSING;
  if (modes & 1u << HC_RELEASE || moving & 2) return DO_OPENING;
  if (modes & 1u << HC_GRIP) return DO_GRIPPING;
  if (check) return DO_CHECK_HAND;
  if (!modes) return DO_MOTORS_OFF;
  return closed ? DO_HOLDING : DO_OPEN;
}

// The elbow input: off, no sensor, not calibrated, following, or waiting (4 + hall_wait).
static const char *const ELBOW_STATES[] = {"off", "no sensor", "not calibrated", "following", "paused", "bend it",
                                           "straighten", "held"};
static int elbow_state(void) {
  if (!settings.in_hall) return 0;
  if (hall_fake < 0 && !hall_present) return 1;
  if (hall_fake < 0 && !hi_hall_calibrated(&settings.hall)) return 2;
  if (hall_wait == WAIT_HELD) return 4 + WAIT_HELD;
  return hall_following ? 3 : 4 + hall_wait;
}
static int drawn_action = -1, drawn_elbow = -1;  // what the last frame showed: a change asks for a new one

// Charge of the 2S LiPo from its voltage at rest. The usual rest curve (per cell, 3.27 V empty ..
// 4.20 V full in steps of 5 %), scaled so the nominal 3.70 V per cell (7.4 V) is 0 %: the user
// doesn't want it run below nominal (2026-11-28; at 0 % the screen and USB say to charge it).
#define BATTERY_EMPTY_MV 3700
static float rest_curve_pct(float mv) {
  static const uint16_t MV[] = {3270, 3610, 3690, 3710, 3730, 3750, 3770, 3790, 3800, 3820, 3840,
                                3850, 3870, 3910, 3950, 3980, 4020, 4080, 4110, 4150, 4200};
  if (mv <= MV[0]) return 0;
  for (size_t i = 1; i < LEN(MV); ++i) {
    if (mv < MV[i]) return 5 * (i - 1 + (mv - MV[i - 1]) / (MV[i] - MV[i - 1]));
  }
  return 100;
}
static int battery_pct(float volts) {
  const float empty = rest_curve_pct(BATTERY_EMPTY_MV);
  return lroundf(fmaxf(0, (rest_curve_pct(volts * 500) - empty) * 100 / (100 - empty)));
}
static float battery_volts = 0;  // the frames' supply voltage, smoothed

static void draw_screen(uint32_t now) {
  float closure[COUNT];  // of the closed limit; NAN: no bar (offline, not homed, no closed limit)
  int check = 0;
  uint8_t top = 0, hot = 0;
  const uint32_t saved = control_lock();
  const int action = hand_action();
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    closure[s->index] = s->link != LINK_OFFLINE && a->homed && a->theta_max > 0 ? a->theta / a->theta_max : NAN;
    if (!check && s->check_hand) check = s->id;
    if (s->link == LINK_OFFLINE) continue;
    if (s->voltage > top) top = s->voltage;
    if (s->temperature > hot) hot = s->temperature;
  }
  // Averages since the last frame; without any (the first frame, or no servo answering), the last readings.
  const float volts = supply_samples ? supply_v10 * 0.1f / supply_samples : top * 0.1f;
  const float amps = supply_samples ? supply_raw * (MA_PER_UNIT * 1e-3f) / supply_samples : 0;
  supply_v10 = supply_raw = supply_samples = 0;
  control_unlock(saved);
  // Smoothed so the load doesn't move the %; a jump (power switched on or off) is taken at once.
  battery_volts = fabsf(volts - battery_volts) > 0.5f ? volts : battery_volts + 0.3f * (volts - battery_volts);
  // Under the nominal voltage for two frames in a row (not one frame's dip under load, or the supply
  // coming up): CHARGE on the screen, said once; again only after it was back above 5 %.
  static uint8_t zero_frames = 0;
  static bool battery_low = false;
  const int battery = battery_volts >= MIN_SERVO_VOLTS10 * 0.1f ? battery_pct(battery_volts) : -1;
  zero_frames = battery == 0 ? (zero_frames < 2 ? zero_frames + 1 : 2) : 0;
  if (zero_frames == 2 && !battery_low) {
    battery_low = true;
    say("# battery: %.1f V, 0 %% (below the nominal 7.4 V): charge it", battery_volts);
    buzz(BUZZ_LOW, LEN(BUZZ_LOW), BUZZ_HZ, BUZZ_DUTY, "low battery");
  } else if (battery >= 5) {
    battery_low = false;
  }
  drawn_action = action;
  drawn_elbow = elbow_state();
  char text[48];
  gfx_set_rotation(&screen, SCREEN_ROTATION);
  gfx_fill_screen(&screen, PAPER);
  gfx_set_text_wrap(&screen, false);
  gfx_set_font(&screen, NULL);  // built-in 6 x 8 font: y is the top
  const int16_t width = screen.width;

  // Top bar: battery icon, %, volts; current and power; hottest servo, uptime.
  gfx_fill_rect(&screen, 0, 0, width, TOP_BAR, INK);
  gfx_fill_rect(&screen, 3, 2, 18, 8, PAPER);
  gfx_fill_rect(&screen, 4, 3, 16, 6, INK);
  gfx_fill_rect(&screen, 21, 4, 2, 4, PAPER);
  gfx_set_text_color(&screen, PAPER);
  if (battery_low && battery >= 0) {
    snprintf(text, sizeof text, "CHARGE %.1fV  %.2fA %.1fW", battery_volts, amps, volts * amps);
  } else if (battery >= 0) {
    gfx_fill_rect(&screen, 5, 4, (battery * 14 + 50) / 100, 4, PAPER);
    snprintf(text, sizeof text, "%d%% %.1fV  %.2fA %.1fW", battery, battery_volts, amps, volts * amps);
  } else if (battery_volts > 0) {
    snprintf(text, sizeof text, "%.1fV  %.2fA %.1fW", battery_volts, amps, volts * amps);
  } else {
    snprintf(text, sizeof text, "no servo");
  }
  print_at(27, 2, text);
  const uint32_t up = now / 1000;
  const int n = hot ? snprintf(text, sizeof text, "%uC  ", hot) : 0;
  snprintf(text + n, sizeof text - n, "%lu:%02lu:%02lu", (unsigned long)(up / 3600), (unsigned long)(up / 60 % 60),
           (unsigned long)(up % 60));
  print_aligned(0, width - 3, 2, text, true);
  if (phone) {  // a Bluetooth rune (5 x 9) 3 px left of that text: a phone is connected
    static const uint8_t RUNE[9] = {0x04, 0x06, 0x15, 0x0E, 0x04, 0x0E, 0x15, 0x06, 0x04};  // bit 4: left column
    int16_t x1, y1;
    uint16_t w, h;
    gfx_text_bounds(&screen, text, 0, 2, &x1, &y1, &w, &h);
    const int16_t x = width - 3 - (int16_t)w - 3 - 5;
    for (int r = 0; r < 9; ++r) {
      for (int c = 0; c < 5; ++c) {
        if (RUNE[r] >> (4 - c) & 1) gfx_pixel(&screen, x + c, 1 + r, PAPER);
      }
    }
  }

  // What the hand is doing.
  gfx_set_text_color(&screen, INK);
  if (action == DO_CHECK_HAND) snprintf(text, sizeof text, "CHECK HAND (M%d)", check);
  else snprintf(text, sizeof text, "%s", ACTION_NAMES[action]);
  gfx_set_font(&screen, &FreeSansBold12pt7b);  // y is the baseline
  print_aligned(0, width, ACTION_BASE, text, false);
  gfx_set_font(&screen, NULL);

  // The elbow, and the last word heard.
  gfx_hline(&screen, 0, INPUTS_TOP - 4, width, INK);
  const int e = elbow_state();
  const float elbow = hall_fake >= 0 ? hall_fake : hall.closure;  // -1 no reading
  if (e < 3 || elbow < 0) snprintf(text, sizeof text, "ELBOW %s", ELBOW_STATES[e]);
  else snprintf(text, sizeof text, "ELBOW %ld%% %s", lroundf(elbow * 100), ELBOW_STATES[e]);
  print_at(3, INPUTS_TOP, text);
  if (!settings.in_voice) snprintf(text, sizeof text, "voice off");
  else if (heard) snprintf(text, sizeof text, "heard: %s", heard);
  else snprintf(text, sizeof text, "say \"%s\"", kws_labels[KWS_WAKE_CLASS]);
  print_aligned(0, width - 3, INPUTS_TOP, text, true);

  // The fingers.
  gfx_hline(&screen, 0, FINGERS_TOP - 4, width, INK);
  for (int i = 0; i < COUNT; ++i) {
    const int16_t y = FINGERS_TOP + i * FINGER_ROW;
    gfx_fill_rect(&screen, 0, y + 1, 16, 13, INK);
    gfx_set_text_color(&screen, PAPER);
    snprintf(text, sizeof text, "M%u", IDS[i]);
    print_at(2, y + 4, text);
    gfx_set_text_color(&screen, INK);
    if (isnan(closure[i])) {
      print_at(BAR_X, y + 4, "--");
      continue;
    }
    gfx_fill_rect(&screen, BAR_X, y + 1, BAR_W, 13, INK);
    gfx_fill_rect(&screen, BAR_X + 1, y + 2, BAR_W - 2, 11, PAPER);
    gfx_fill_rect(&screen, BAR_X + 2, y + 3, lroundf(fmaxf(0, fminf(1, closure[i])) * (BAR_W - 4)), 9, INK);
    snprintf(text, sizeof text, "%ld%%", lroundf(closure[i] * 100));
    print_aligned(0, width - 3, y + 4, text, true);
  }
}

static void report_link(void) {
  if (screen_link.answering) say("# display: connected");
  else
    say("# display: no answer at I2C 0x%02X on pins 24/25 (Wire error %u); retrying every %lu s", EPD_ADDRESS,
        screen_link.error, (unsigned long)(FRAME_MS / 1000));
}

static void set_answering(bool answering, uint8_t error) {
  screen_link.error = error;
  if (answering == screen_link.answering && screen_link.reported) return;
  screen_link.answering = answering;
  screen_link.reported = true;
  report_link();
}

static void start_frame(void) {
  const bool full = !screen_link.answering || screen_link.since_full >= FULL_REFRESH_EVERY;
  screen_link.flags = full ? EPD_FLAG_FULL_REFRESH : 0;
  ++screen_link.frame;
  screen_link.next = 0;
  screen_link.retries = 0;
}

static void send_screen_packet(void) {
  if (screen_link.next < 0) return;
  uint8_t packet[EPD_PACKET_BYTES];
  const size_t n = epd_packet(screen_buffer, screen_link.frame, screen_link.next, screen_link.flags, packet);
  const uint8_t error = esp_write(packet, n);
  if (error == I2C_OK) {
    screen_link.retries = 0;
    if (++screen_link.next <= EPD_CHUNKS) return;
    screen_link.next = -1;
    screen_link.since_full = screen_link.flags & EPD_FLAG_FULL_REFRESH ? 0 : screen_link.since_full + 1;
    last_shown = millis();
    set_answering(true, 0);
    return;
  }
  // 2 or 3: not acknowledged. 4: bus stuck or timed out (up to 50 ms per attempt): don't retry.
  if (error != I2C_OTHER && ++screen_link.retries <= LINK_RETRIES) return;
  screen_link.next = -1;
  set_answering(false, error);
}

static void update_screen(uint32_t ms) {
  if (screen_link.next < 0) {
    // The panel takes ~1 s to refresh: a requested frame waits that long after the last one.
    // Not answering, last_shown stays: last_frame keeps the retries as slow.
    if (ms - last_frame >= FRAME_MS ||
        (frame_wanted && ms - last_shown >= MIN_FRAME_MS && ms - last_frame >= MIN_FRAME_MS)) {
      last_frame = ms;
      frame_wanted = false;
      draw_screen(ms);
      start_frame();
    }
  } else if (ms - last_packet >= PACKET_MS && esp_ready()) {
    last_packet = ms;
    send_screen_packet();
  }
}

// ---- Phone link (hand_link.h) -------------------------------------------------
// The companion app on a phone talks Bluetooth to the display's ESP32, which relays it over the
// display's I2C. loop() reads the ESP32's mailbox ('R': a phone connected?, the telemetry period and
// the streams it wants, a chunk of a command line) every LINK_POLL_MS with a phone, LINK_IDLE_MS
// without. Command lines run as USB ones; while a phone is connected, say()'s text ('M'), telemetry
// ('T') and the streams asked for (voice 'V', spectrogram 'F', field 'H', EMG 'G') go back. At most one link
// transaction per loop() pass, LINK_GAP_MS apart and ESP_GAP_US after the last write to the ESP32
// (the screen's too), so the e-ink packets and the hall readings keep their timing. An ESP32 that
// doesn't answer reads (its old firmware) costs one read every LINK_IDLE_MS and prints nothing.
#define LINK_POLL_MS 50
#define LINK_IDLE_MS 500   // without a phone, and after a failed or garbled read
#define LINK_GAP_MS 2      // free bus time after each link transaction
#define LINK_LOST_MS 2000  // no good mailbox this long: the phone is gone
#define LINK_STUCK_MS 500  // after an I2C_OTHER (the bus stuck: each try can block ~50 ms)
#define SPECTRO_QUEUE 8    // log-mel frames waiting for an 'F' packet (power of 2); older ones are dropped
#define FIELD_QUEUE 16     // hall readings waiting for an 'H' packet (power of 2); older ones are dropped
_Static_assert(KWS_NMEL == HL_F_BANDS && KWS_NCLASSES == HL_VOICE_CLASSES, "hand_link.h and lib/kws differ");

typedef struct {
  bool answered;            // a good mailbox came, ever (info() shows the counters from then)
  bool failing;             // the last read failed or was garbled
  uint8_t period, streams;  // the phone's: telemetry period (10 ms units), HL_ST_* bits
  uint8_t seq;              // the last command chunk taken (0: none)
  uint8_t ack;              // a chunk to acknowledge with 'K' (0: none)
  char line[160];           // the command line so far (159 characters, as USB)
  size_t line_len;
  bool line_overflow;
  bool line_done;           // the whole line came: it runs once its last chunk's 'K' is written
  uint32_t next_ms, polled_ms, good_ms, telemetry_ms;
  uint32_t polls, failed, commands, sent, errors;
} PhoneLink;
static PhoneLink phone_link;
static uint8_t voice_packet[1 + HL_VOICE_BYTES];  // the last network run's 'V', without the crc
static bool voice_ready = false;
static uint8_t voice_runs = 0;
static uint8_t spectro[SPECTRO_QUEUE][HL_F_BANDS];  // u8 = 2 (dB + 100)
static int16_t field[FIELD_QUEUE][3];               // 0.01 mT
static uint32_t spectro_head = 0, spectro_tail = 0, field_head = 0, field_tail = 0;  // frames, readings so far
static uint32_t emg_tail = 0;  // the next raw EMG reading for 'G' (emg_raw_head: the control interrupt's)

static void info(void);
static void handle_line(char *text, int from);

static void phone_voice(void) {
  ++voice_runs;
  if (!phone || !(phone_link.streams & HL_ST_VOICE)) return;
  uint8_t *v = voice_packet + 1;
  voice_packet[0] = 'V';
  v[HL_V_RUN] = voice_runs;
  v[HL_V_AWAKE] = hl_clamp(wake.awake, 0, 255);
  v[HL_V_LEVEL] = hl_clamp(lroundf(stream.frame_db[(stream.head + KWS_NFRAMES - 1) % KWS_NFRAMES]), -128, 127);
  v[HL_V_PEAK] = hl_clamp(lroundf(kws_window_peak_db(&stream)), -128, 127);
  v[HL_V_NOISE] = hl_clamp(lroundf(stream.noise_db), -128, 127);
  v[HL_V_THRESHOLD] = hl_clamp(lroundf(detector.threshold * 100), 0, 255);
  for (int k = 0; k < HL_VOICE_CLASSES; ++k) v[HL_V_PROBS + k] = hl_clamp(lroundf(probs[k] * 255), 0, 255);
  voice_ready = true;
}

// The newest log-mel frame, natural logs of the bands' energies: dB = 10 log10(e) = 4.3429 ln(e).
static void phone_frame(void) {
  if (!phone || !(phone_link.streams & HL_ST_SPECTRO)) return;
  const float *e = stream.feats[(stream.head + KWS_NFRAMES - 1) % KWS_NFRAMES];
  uint8_t *f = spectro[spectro_head++ % SPECTRO_QUEUE];
  for (int m = 0; m < HL_F_BANDS; ++m) {
    const float u = 8.6859f * e[m] + 200.5f;  // 2 (dB + 100), rounded below
    f[m] = u < 0 ? 0 : u > 255 ? 255 : (uint8_t)u;
  }
  if (spectro_head - spectro_tail > SPECTRO_QUEUE) ++spectro_tail;
}

static void phone_field(const float b[3]) {
  if (!phone || !(phone_link.streams & HL_ST_FIELD)) return;
  int16_t *f = field[field_head++ % FIELD_QUEUE];
  for (int k = 0; k < 3; ++k) f[k] = hl_clamp(lroundf(b[k] * 100), -32768, 32767);
  if (field_head - field_tail > FIELD_QUEUE) ++field_tail;
}

// A phone connected (USB says so; the phone gets a hello like USB's banner, and the inputs'
// settings as P lines) or went.
static void set_phone(bool on) {
  request_frame();  // the rune
  if (!on) {
    phone = false;
    phone_text_head = phone_text_tail = 0;
    voice_ready = false;
    spectro_tail = spectro_head;
    field_tail = field_head;
    emg_raw_wanted = false;
    emg_tail = emg_raw_head;
    phone_link.period = phone_link.streams = phone_link.seq = phone_link.ack = 0;
    phone_link.line_len = 0;
    phone_link.line_overflow = phone_link.line_done = false;
    say("# phone: disconnected");
    return;
  }
  say_to = TO_USB;
  say("# phone: connected");
  phone = true;
  say_to = TO_PHONE;
  say("# del2 v%s; settings %s", VERSION, from_eeprom ? "from EEPROM" : "built-in (none saved)");
  const uint32_t saved = control_lock();
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->home_note[0]) say("# last homeall: %s", s->home_note);
  }
  if (startup_buzz_at) say("# buzz: at start-up, %.1f s after the reset", (startup_buzz_at - 1) / 1000.0f);
  info();
  control_unlock(saved);
  // The settings the app tunes: the inputs' and the grip's.
  static const char *const TUNABLE[] = {"in_voice", "voice_threshold", "in_hall", "hall_open", "hall_closed",
                                        "hall_gamma", "hall_dead", "hall_tau", "in_emg", "emg_clench", "emg_relax",
                                        "emg_hold", "emg_refractory", "emg_env_tau", "grip", "grip_max"};
  for (size_t i = 0; i < LEN(TUNABLE); ++i) print_param(find_param(TUNABLE[i]));
  say_to = TO_USB | TO_PHONE;
}

// Reads the mailbox: the phone's state, and a command chunk to take (once) and acknowledge.
static void poll_mailbox(uint32_t ms) {
  uint8_t m[HL_MAILBOX_BYTES];
  PhoneLink *l = &phone_link;
  l->failing = i2c_read(I2C_BUS4, EPD_ADDRESS, m, HL_MAILBOX_BYTES) != HL_MAILBOX_BYTES || m[0] != 'R' ||
               m[HL_R_LEN] > HL_CMD_CHUNK || ((m[HL_R_FLAGS] & HL_CMD) && !m[HL_R_SEQ]) ||
               epd_crc8(m, HL_MAILBOX_BYTES - 1) != m[HL_MAILBOX_BYTES - 1];
  if (l->failing) {
    ++l->failed;
    return;
  }
  ++l->polls;
  l->answered = true;
  l->good_ms = ms;
  if (!(m[HL_R_FLAGS] & HL_PHONE) != !phone) set_phone(!phone);
  if (!phone) return;
  l->period = m[HL_R_PERIOD];
  l->streams = m[HL_R_STREAMS];
  if (!(l->streams & HL_ST_VOICE)) voice_ready = false;  // what waits for a stream turned off goes
  if (!(l->streams & HL_ST_SPECTRO)) spectro_tail = spectro_head;
  if (!(l->streams & HL_ST_FIELD)) field_tail = field_head;
  emg_raw_wanted = l->streams & HL_ST_EMG;
  if (!emg_raw_wanted) emg_tail = emg_raw_head;
  if (!(m[HL_R_FLAGS] & HL_CMD)) {  // none waiting: the next chunk is new, whatever its seq (a reset ESP32's is 1)
    l->seq = 0;
    l->line_len = 0;
    l->line_overflow = false;
    return;
  }
  l->ack = m[HL_R_SEQ];  // every chunk read, a repeated one too
  if (m[HL_R_SEQ] == l->seq) return;  // taken already: a line never runs twice
  l->seq = m[HL_R_SEQ];
  for (int i = 0; i < m[HL_R_LEN]; ++i) {
    const char c = m[HL_R_TEXT + i];
    if (c == '\n' || c == '\r') continue;
    if (l->line_len < sizeof l->line - 1) l->line[l->line_len++] = c;
    else l->line_overflow = true;
  }
  if (m[HL_R_FLAGS] & HL_MORE) return;
  l->line[l->line_len] = '\0';
  l->line_done = true;
}

// The line whose last chunk's 'K' was just written: the ESP32 drops it, so even a line that resets
// the Teensy (wdtest) runs only once.
static void run_phone_line(void) {
  PhoneLink *l = &phone_link;
  l->line_done = false;
  if (l->line_overflow) {
    say("ERR line too long");
  } else if (l->line_len) {
    ++l->commands;
    say("# phone: %s", l->line);
    handle_line(l->line, FROM_PHONE);
  }
  l->line_len = 0;
  l->line_overflow = false;
}

static void put_i16(uint8_t *p, float v) { hl_put16(p, hl_clamp(lroundf(v), -32768, 32767)); }
static void put_u16(uint8_t *p, float v) { hl_put16(p, hl_clamp(lroundf(v), 0, 65535)); }

// 'T': the S line's and the screen's numbers. Returns its length without the crc.
static int telemetry(uint8_t *p) {
  uint8_t *t = p + 2;
  p[0] = 'T';
  p[1] = HL_VERSION;
  const uint32_t saved = control_lock();
  hl_put32(t + HL_T_MS, millis());
  t[HL_T_ACTION] = hand_action();
  t[HL_T_ELBOW] = elbow_state();
  t[HL_T_INPUTS] = (settings.in_voice ? HL_IN_VOICE : 0) | (wake.awake > 0 ? HL_IN_AWAKE : 0) |
                   (settings.in_emg ? HL_IN_EMG : 0) | (settings.in_hall ? HL_IN_HALL : 0) |
                   (hall_present ? HL_IN_HALL_FOUND : 0) | (hall_following ? HL_IN_FOLLOWING : 0) |
                   (hall_fake >= 0 ? HL_IN_HALL_FAKE : 0);
  t[HL_T_CLOSURE] = hall_fake >= 0                       ? hl_clamp(lroundf(hall_fake * 100), 0, 100)
                    : hall_present && hall.closure >= 0 ? hl_clamp(lroundf(hall.closure * 100), 0, 100)
                                                        : HL_NONE;
  put_u16(t + HL_T_FIELD, hall_present ? hall.b * 100 : 0);
  t[HL_T_BATTERY] = battery_volts >= MIN_SERVO_VOLTS10 * 0.1f ? battery_pct(battery_volts) : HL_NONE;
  t[HL_T_LOAD] = hl_clamp(lroundf(load_pct), 0, 100);
  put_u16(t + HL_T_EMG, emg.s);  // 0: the input isn't read
  put_u16(t + HL_T_EMG_THR, emg_threshold());
  put_u16(t + HL_T_GRIP, P->grip * 1000);
  put_u16(t + HL_T_GRIP_MAX, P->grip_max * 1000);
  t[HL_T_HEARD] = heard_word;
  t[HL_T_HEARD_N] = heard_count;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {  // as print_status()
    const hc_axis *a = &s->ax;
    uint8_t *q = t + HL_T_SERVOS + s->index * HL_SERVO_BYTES;
    const bool active = s->link == LINK_ACTIVE;
    hc_current_kind kind;
    q[HL_S_ID] = s->id;
    q[HL_S_LINK] = s->link;
    q[HL_S_MODE] = active ? (int8_t)a->mode : -1;
    q[HL_S_FLAGS] = (a->homed ? HL_SF_HOMED : 0) | (a->table.span > 0 ? HL_SF_TABLE : 0) |
                    (a->theta_max > 0 ? HL_SF_LIMIT : 0) | (settings.dir[s->index] ? HL_SF_DIR : 0) |
                    (s->homing != HOMING_NO ? HL_SF_HOMING : 0) | (s->check_hand ? HL_SF_CHECK : 0);
    put_i16(q + HL_S_DEG, a->theta / DEG * 10);
    put_i16(q + HL_S_REF, (active ? a->ref : a->theta) / DEG * 10);
    put_i16(q + HL_S_LIMIT, a->theta_max / DEG * 10);
    put_i16(q + HL_S_MA, (active ? a->i_meas : current_amps(s, &kind)) * 1000);
    put_i16(q + HL_S_REF_MA, a->i_ref * 1000);
    put_i16(q + HL_S_DUTY, a->duty * 1000);
    put_i16(q + HL_S_TORQUE, a->tau * 1000);
    put_i16(q + HL_S_OBJECT, hc_external(a, P) * 1000);
    put_i16(q + HL_S_GRIP, (active && a->mode == HC_GRIP ? a->tau_cmd : 0) * 1000);
    q[HL_S_VOLTS] = s->voltage;
    q[HL_S_TEMP] = s->temperature;
    q[HL_S_ALARM] = s->alarm;
  }
  control_unlock(saved);
  return 2 + HL_TELEMETRY_BYTES;
}

// One link transaction, the most urgent first: 'K' (then the line it completes runs), the mailbox
// when due, then while a phone is connected 'M', 'T', 'V', 'H', 'G', 'F'. loop().
static void update_link(uint32_t ms) {
  PhoneLink *l = &phone_link;
  if ((int32_t)(ms - l->next_ms) < 0 || !esp_ready()) return;
  if (phone && ms - l->good_ms >= LINK_LOST_MS) set_phone(false);
  const uint32_t telemetry_ms = l->period < 2 ? 20u : l->period * 10u;
  uint8_t p[128];  // the ESP32's I2C buffer
  int n = 0;
  if (l->ack) {
    p[n++] = 'K';
    p[n++] = l->ack;
    l->ack = 0;
  } else if (ms - l->polled_ms >= (phone && !l->failing ? LINK_POLL_MS : LINK_IDLE_MS)) {
    l->polled_ms = ms;
    poll_mailbox(ms);
    l->next_ms = millis() + LINK_GAP_MS;
    return;
  } else if (!phone) {
    return;
  } else if (phone_text_head != phone_text_tail) {  // taken from the ring once written
    const uint32_t k = phone_text_head - phone_text_tail;
    p[n++] = 'M';
    p[n++] = k < HL_TEXT_MAX ? k : HL_TEXT_MAX;
    for (uint32_t i = 0; i < p[1]; ++i) p[n++] = phone_text[(phone_text_tail + i) % PHONE_TEXT];
  } else if (l->period && ms - l->telemetry_ms >= telemetry_ms) {
    l->telemetry_ms += telemetry_ms;  // on the period's grid, so a late packet doesn't make the next one late
    if (ms - l->telemetry_ms >= telemetry_ms) l->telemetry_ms = ms;  // more than a period behind: no burst
    n = telemetry(p);
  } else if (voice_ready) {
    voice_ready = false;
    memcpy(p, voice_packet, sizeof voice_packet);
    n = sizeof voice_packet;
  } else if (field_head - field_tail >= HL_H_SAMPLES) {
    p[n++] = 'H';
    p[n++] = (uint8_t)field_tail;
    for (int i = 0; i < HL_H_SAMPLES; ++i, ++field_tail) {
      for (int k = 0; k < 3; ++k, n += 2) hl_put16(p + n, field[field_tail % FIELD_QUEUE][k]);
    }
  } else if (emg_raw_head - emg_tail >= HL_G_SAMPLES) {
    const uint32_t saved = control_lock();  // the control interrupt writes the ring
    if (emg_raw_head - emg_tail > EMG_RAW) emg_tail = emg_raw_head - EMG_RAW;  // the oldest were overwritten
    p[n++] = 'G';
    p[n++] = (uint8_t)emg_tail;
    put_u16(p + n, emg.s);  // as 'T'
    put_u16(p + n + 2, emg_threshold());
    n += 4;
    for (int i = 0; i < HL_G_SAMPLES; ++i, ++emg_tail, n += 2) hl_put16(p + n, emg_raw[emg_tail % EMG_RAW]);
    control_unlock(saved);
  } else if (spectro_head - spectro_tail >= HL_F_FRAMES) {
    p[n++] = 'F';
    p[n++] = (uint8_t)spectro_tail;
    for (int i = 0; i < HL_F_FRAMES; ++i, ++spectro_tail, n += HL_F_BANDS)
      memcpy(p + n, spectro[spectro_tail % SPECTRO_QUEUE], HL_F_BANDS);
  } else {
    return;
  }
  p[n] = epd_crc8(p, n);
  const int error = esp_write(p, n + 1);
  if (error == I2C_OK) {
    ++l->sent;
    if (p[0] == 'M') phone_text_tail += p[1];
  } else {
    ++l->errors;
  }
  l->next_ms = millis() + (error == I2C_OTHER ? LINK_STUCK_MS : LINK_GAP_MS);
  if (p[0] == 'K' && l->line_done) run_phone_line();
}

// ---- Status -----------------------------------------------------------------
// S <ms> <dropped lines> <overruns> then per servo (as the torque env):
// id,link,mode,flags,deg x100,ref deg x100,mA,ref mA,duty x10 (0.1 %),torque mN*m,external mN*m,
// grip mN*m,volts x10,C,alarm. mode: hc_mode, -1 when the Teensy isn't driving it. flags: 1 homed,
// 2 spring table, 4 closed limit set, 8 closing direction set. Then the inputs, as key=value:
// voice (on), awake, heard (last word, - none), emg (on), emg_env (the level, 0 while the input
// isn't read), emg_thr (emg_clench, 0 not calibrated) in counts, hall (on),
// hall_ok (sensor found), hall_pct (closure, -1 none), hall_follow, homing and check (bit per servo:
// homeall running; homeall refused the stop it found).
static void print_status(void) {
  char b[512];
  int n;
  const uint32_t saved = control_lock();
  n = snprintf(b, sizeof b, "S %lu %lu %lu", (unsigned long)millis(), (unsigned long)dropped,
               (unsigned long)overruns);
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    const int flags = (a->homed ? 1 : 0) | (a->table.span > 0 ? 2 : 0) | (a->theta_max > 0 ? 4 : 0) |
                      (settings.dir[s->index] ? 8 : 0);
    const bool active = s->link == LINK_ACTIVE;
    const float grip = active && a->mode == HC_GRIP ? a->tau_cmd : 0;
    hc_current_kind kind;
    const float amps = active ? a->i_meas : current_amps(s, &kind);
    n += snprintf(b + n, sizeof b - n, " %u,%d,%d,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u", s->id, (int)s->link,
                  active ? (int)a->mode : -1, flags, lroundf(a->theta / DEG * 100),
                  lroundf((active ? a->ref : a->theta) / DEG * 100), lroundf(amps * 1000), lroundf(a->i_ref * 1000),
                  lroundf(a->duty * 1000), lroundf(a->tau * 1000), lroundf(hc_external(a, P) * 1000),
                  lroundf(grip * 1000), s->voltage, s->temperature, s->alarm);
  }
  control_unlock(saved);
  int homing = 0, check = 0;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    homing |= (s->homing != HOMING_NO) << s->index;
    check |= s->check_hand << s->index;
  }
  n += snprintf(b + n, sizeof b - n,
                " voice=%d awake=%d heard=%s emg=%d emg_env=%ld emg_thr=%ld hall=%d hall_ok=%d hall_pct=%ld"
                " hall_follow=%d homing=%d check=%d",
                (int)settings.in_voice, wake.awake > 0, heard ? heard : "-", (int)settings.in_emg, lroundf(emg.s),
                lroundf(emg_threshold()), (int)settings.in_hall, hall_present,
                hall_fake >= 0 ? lroundf(hall_fake * 100) : hall_present && hall.closure >= 0 ? lroundf(hall.closure * 100) : -1L,
                hall_following, homing, check);
  b[n++] = '\n';
  send(b, n);
}

// ---- Commands (loop(), inside a control lock) -------------------------------
static void help(void) {
  say("# del2: Delivery 2 as one impedance law, with voice, EMG and elbow inputs (README section 9).");
  say("# One command per line; [s] = servo 1-3, none = all.");
  say("# enable [s] (hold here) | free [s] | stop [s] (hold) | home [s] (relax open, that is 0) | zero [s]");
  say("# grab [s] | release [s] | grip <N*m> | open [s] (only tension) | move <s> <deg> | torque <s> <N*m>");
  say("# cal [s] [together] (empty hand; one finger at a time unless together) | max <s> <deg|here> | dir <s> <1|-1> | table [s]");
  say("# homeall [s] [fresh] (hand open and empty: find the closed stop, calibrate if needed, open; fresh: ignore the saved limit)");
  say("# park [s] (open, then torque off)");
  say("# pose <point|rest> | pose <name> <deg|-> <deg|-> <deg|-> | pose <name> here | poses");
  say("# word <open|close|point|hold|stop> (as if spoken; hold and stop: the elbow waits for another command)");
  say("# voice on|off | emg on|off | emg | hall on|off | hall open | hall closed (calibrate) | hall");
  say("# set <name> <value> | get [name] | save | load | defaults | log <n> (L line every n cycles, 0 off)");
  say("# info | status | wdtest (hangs: the watchdog must reset the Teensy) | help");
}

// The EMG detector for `emg` and info: "level <s>, relax <r>, clench <c> counts" or "level <s>, not calibrated".
static const char *emg_text(void) {
  static char b[64];
  if (hi_emg_calibrated(&settings.emg)) {
    snprintf(b, sizeof b, "level %.0f, relax %.0f, clench %.0f counts", (double)emg.s, (double)settings.emg.relax,
             (double)settings.emg.clench);
  } else {
    snprintf(b, sizeof b, "level %.0f, not calibrated", (double)emg.s);
  }
  return b;
}

static void info(void) {
  say("# del2 v%s, %.0f Hz, cycle max %lu us, overruns %lu, dropped lines %lu, log lost %lu, settings %s, watchdog %s",
      VERSION, (double)settings.rate_hz, (unsigned long)max_cycle_us, (unsigned long)overruns, (unsigned long)dropped,
      (unsigned long)log_lost, from_eeprom ? "from EEPROM" : "built-in", watchdog_on ? "on" : "off");
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    say("# M%u %s %s, dir %d, %s, max %.1f deg, %s, at %.1f deg, %ld mA, %u.%u V, %u C, alarm 0x%02X", s->id,
        LINK_NAMES[s->link], s->link == LINK_ACTIVE ? hc_mode_name(a->mode) : "-", settings.dir[s->index],
        a->homed ? "homed" : "not homed", a->theta_max / DEG, a->table.span > 0 ? "spring table" : "no spring table",
        a->theta / DEG, (long)lroundf(s->current_raw * MA_PER_UNIT), s->voltage / 10, s->voltage % 10, s->temperature,
        s->alarm);
    if (s->link == LINK_OFFLINE) continue;
    if (open_angle[s->index] < 0)
      say("# M%u encoder angle %d, no open angle (homeall, then save)", s->id, angle_of(s->native));
    else
      say("# M%u encoder angle %d, open angle %d: %.1f deg from open (the axis: %.1f)", s->id, angle_of(s->native),
          open_angle[s->index], open_theta(s) / DEG, a->theta / DEG);
  }
  say("# voice %s: %s %s, run %.0f us (max %.0f), CPU %.1f %%, threshold %.2f%s", settings.in_voice ? "on" : "off",
      kws_model_arch, kws_model_int8 ? "int8" : "float", us_of(last_infer_cycles), us_of(max_infer_cycles), load_pct,
      detector.threshold, kws_error ? ", NETWORK ERROR" : "");
  say("# emg %s: %s; hall %s: %s, |B| %.2f mT, closure %ld %%%s", settings.in_emg ? "on" : "off", emg_text(),
      settings.in_hall ? "on" : "off", hall_present ? "sensor found" : "no sensor", (double)hall.b,
      lroundf(hall.closure * 100), hall_following ? ", following" : "");
  const PhoneLink *l = &phone_link;
  if (l->answered)  // the display's ESP32 has the phone link
    say("# phone %s: mailbox read %lu, failed %lu; %lu commands, %lu packets sent, %lu write errors, %lu lines dropped",
        phone ? "connected" : "not connected", (unsigned long)l->polls, (unsigned long)l->failed,
        (unsigned long)l->commands, (unsigned long)l->sent, (unsigned long)l->errors,
        (unsigned long)phone_text_dropped);
  max_cycle_us = 0;
  max_infer_cycles = 0;
}

// Parses "1".."3" or "all" (or nothing: all) into sel. False if invalid.
static bool pick(const char *tok, bool sel[COUNT]) {
  for (int i = 0; i < COUNT; ++i) sel[i] = !tok || !strcmp(tok, "all");
  if (!tok || !strcmp(tok, "all")) return true;
  char *end;
  const long id = strtol(tok, &end, 10);
  for (int i = 0; i < COUNT; ++i) {
    if (!*end && id == IDS[i]) return sel[i] = true;
  }
  return false;
}

static bool number(const char *tok, float *v) {
  if (!tok) return false;
  char *end;
  *v = strtof(tok, &end);
  return *tok && !*end && fabsf(*v) < 1e30f;  // also rejects nan
}

// Applies f(s, arg) to each selected servo; f returns NULL or why it refused. Refusals are reported
// per servo; OK if at least one servo accepted.
static void each(const char *cmd, const bool sel[COUNT], bool need_active, const char *(*f)(Servo *s, float arg),
                 float arg) {
  int ok = 0, tried = 0;
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!sel[s->index]) continue;
    ++tried;
    const char *why = need_active ? activate(s) : NULL;
    if (!why) why = f(s, arg);
    if (why) say("# M%u: %s", s->id, why);
    else ++ok;
  }
  if (ok) say("OK %s", cmd);
  else say("ERR %s: %s", cmd, tried ? "no servo accepted it" : "no servo selected");
}

// What each() applies, per command.
static const char *op_enable(Servo *s, float arg) { (void)s, (void)arg; return NULL; }

static const char *op_free(Servo *s, float arg) {
  (void)arg;
  if (s->link == LINK_OFFLINE) return "offline";
  free_servo(s);
  return NULL;
}

static const char *op_hold(Servo *s, float arg) { (void)arg; return hc_hold(&s->ax); }
static const char *op_home(Servo *s, float arg) { (void)arg; return hc_home(&s->ax); }

static const char *op_zero(Servo *s, float arg) {
  (void)arg;
  if (s->link == LINK_OFFLINE) return "offline";
  hc_set_zero(&s->ax, theta_raw(s), 1);
  open_angle[s->index] = zero_angle(s);  // here is open (save keeps it)
  return NULL;
}

static const char *op_open(Servo *s, float arg) { (void)arg; return hc_open(&s->ax); }
static const char *op_grab(Servo *s, float arg) { (void)arg; return hc_grab(&s->ax, P); }
static const char *op_release(Servo *s, float arg) { (void)arg; return hc_release(&s->ax, P); }

static const char *op_cal(Servo *s, float together) {
  if (!s->ax.homed || s->ax.theta_max <= 0) return "needs home and a closed limit (max)";
  if (together || !any_sweeping()) return hc_cal(&s->ax, P);
  hc_hold(&s->ax);
  s->cal_waiting = true;
  say("# M%u: calibrates after the finger before it", s->id);
  return NULL;
}

static const char *op_move(Servo *s, float goal) { return hc_move(&s->ax, P, goal); }
static const char *op_torque(Servo *s, float tau) { return hc_torque(&s->ax, tau); }

static const char *set_max(Servo *s, float limit) {
  if (!s->ax.homed) return "home it first: the limit is measured from open";
  if (limit <= 0) return "the closed limit must be above 0";
  settings.theta_max[s->index] = s->ax.theta_max = limit;
  say("# M%u closed limit %.1f deg; save to keep it", s->id, limit / DEG);
  return NULL;
}
static const char *op_max_here(Servo *s, float arg) { (void)arg; return set_max(s, s->ax.theta); }
static const char *op_max_deg(Servo *s, float deg) { return set_max(s, deg * DEG); }

static const char *op_dir(Servo *s, float d) {
  if (s->link == LINK_ACTIVE) return "free it first";
  settings.dir[s->index] = (int8_t)d;
  hc_set_zero(&s->ax, theta_raw(s), 0);  // positions changed sign: home again
  return NULL;
}

static const char *op_homeall(Servo *s, float fresh) {
  const char *why = start_homing(s);
  if (!why) s->fresh = fresh != 0;
  return why;
}

static const char *op_park(Servo *s, float arg) {
  (void)arg;
  if (s->link == LINK_OFFLINE) return "offline";
  if (s->link != LINK_ACTIVE || !s->ax.homed) {
    free_servo(s);
    say("# M%u isn't homed: torque off where it is", s->id);
    return NULL;
  }
  hc_release(&s->ax, P);
  s->parking = true;
  return NULL;
}

static bool any_active(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link == LINK_ACTIVE) return true;
  }
  return false;
}

// Spring tables and limits live in the axes too; copy them in after a load. A servo whose closing
// direction changed must be homed again.
static void apply_settings(const int8_t *previous_dir) {
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    s->ax.theta_max = settings.theta_max[s->index];
    s->ax.table = settings.table[s->index];
    if (previous_dir && previous_dir[s->index] != settings.dir[s->index] && s->link != LINK_OFFLINE) {
      hc_set_zero(&s->ax, theta_raw(s), 0);
    }
  }
  detector.threshold = settings.voice_threshold;
  hi_emg_reset(&emg);  // the EMG lines may be new
}

static void print_pose(int p) {
  char b[80];
  int n = snprintf(b, sizeof b, "# pose %s:", POSE_NAMES[p]);
  for (int i = 0; i < COUNT; ++i) {
    const float v = settings.pose[p][i];
    n += isnan(v) ? snprintf(b + n, sizeof b - n, " -") : snprintf(b + n, sizeof b - n, " %.1f", v / DEG);
  }
  say("%s deg", b);
}

static int find_pose(const char *name) {
  for (int p = 0; p < POSES; ++p) {
    if (name && !strcmp(name, POSE_NAMES[p])) return p;
  }
  return -1;
}

static bool on_off(const char *tok, float *v) {
  if (!tok) return false;
  if (!strcmp(tok, "on") || !strcmp(tok, "1")) *v = 1;
  else if (!strcmp(tok, "off") || !strcmp(tok, "0")) *v = 0;
  else return false;
  return true;
}

// One command line, split into argv (lower case), from USB or the phone. Inside a control lock
// (handle_line()).
static void command(int argc, char **argv, int from) {
  const char *cmd = argv[0];
  const char *a1 = argc > 1 ? argv[1] : NULL;
  const char *a2 = argc > 2 ? argv[2] : NULL;
  bool sel[COUNT];
  float v = 0;

  // Commands that move the hand take it from the elbow, and stop homeall.
  static const char *const MOVING[] = {"enable", "free", "stop", "hold", "home", "zero", "open", "grab", "release",
                                       "cal", "move", "torque", "pose", "homeall", "park", "word"};
  for (size_t i = 0; i < LEN(MOVING); ++i) {
    if (strcmp(cmd, MOVING[i]) || (!strcmp(cmd, "pose") && argc > 2)) continue;
    // word's actions pause it themselves, with the word's wait (act_open, act_close, ...).
    if (strcmp(cmd, "word"))
      pause_hall(from, !strcmp(cmd, "open") || !strcmp(cmd, "release")                 ? WAIT_STRAIGHT
                       : !strcmp(cmd, "stop") || !strcmp(cmd, "hold") ? WAIT_HELD
                                                                     : WAIT_BENT);
    if (strcmp(cmd, "word") && strcmp(cmd, "homeall")) abort_homing(SOURCE_NAMES[from]);
  }

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    help();
    say("OK help");
  } else if (!strcmp(cmd, "info")) {
    info();
    say("OK info");
  } else if (!strcmp(cmd, "status")) {
    print_status();
    say("OK status");
  } else if (!strcmp(cmd, "enable") && pick(a1, sel)) {
    each(cmd, sel, true, op_enable, 0);
  } else if (!strcmp(cmd, "free") && pick(a1, sel)) {
    each(cmd, sel, false, op_free, 0);
  } else if ((!strcmp(cmd, "stop") || !strcmp(cmd, "hold")) && pick(a1, sel)) {
    each(cmd, sel, true, op_hold, 0);
  } else if (!strcmp(cmd, "home") && pick(a1, sel)) {
    each(cmd, sel, true, op_home, 0);
  } else if (!strcmp(cmd, "zero") && pick(a1, sel)) {
    each(cmd, sel, false, op_zero, 0);
  } else if (!strcmp(cmd, "open") && pick(a1, sel)) {
    each(cmd, sel, true, op_open, 0);
  } else if (!strcmp(cmd, "grab") && pick(a1, sel)) {
    each(cmd, sel, true, op_grab, 0);
  } else if (!strcmp(cmd, "release") && pick(a1, sel)) {
    each(cmd, sel, true, op_release, 0);
  } else if (!strcmp(cmd, "cal") && (!a1 || strcmp(a1, "together") || argc == 2) &&
             pick(a1 && strcmp(a1, "together") ? a1 : NULL, sel)) {
    // One finger at a time: the others hold and wait (sweep_next()). "together": all at once, for
    // fingers that can't meet.
    const bool together = (a1 && !strcmp(a1, "together")) || (a2 && !strcmp(a2, "together"));
    each(cmd, sel, true, op_cal, together);
  } else if (!strcmp(cmd, "grip") && number(a1, &v) && v >= 0 && v <= P->grip_max) {
    P->grip = v;
    say("OK grip %.3f", (double)v);
  } else if (!strcmp(cmd, "move") && a1 && strcmp(a1, "all") && pick(a1, sel) && number(a2, &v)) {
    each(cmd, sel, true, op_move, v * DEG);
  } else if (!strcmp(cmd, "torque") && a1 && strcmp(a1, "all") && pick(a1, sel) && number(a2, &v)) {
    each(cmd, sel, true, op_torque, v);
  } else if (!strcmp(cmd, "max") && a1 && strcmp(a1, "all") && pick(a1, sel) && a2) {
    const bool here = !strcmp(a2, "here");
    if (!here && !(number(a2, &v) && v >= 0 && v <= 3600)) return say("ERR max <servo> <deg|here>");
    each(cmd, sel, false, here ? op_max_here : op_max_deg, v);
  } else if (!strcmp(cmd, "dir") && a1 && strcmp(a1, "all") && pick(a1, sel) && number(a2, &v) &&
             (v == 1 || v == -1)) {
    each(cmd, sel, false, op_dir, v);
  } else if (!strcmp(cmd, "table") && pick(a1, sel)) {
    for (const Servo *s = servos; s < servos + COUNT; ++s) {
      if (sel[s->index]) print_table(s);
    }
    say("OK table");
  } else if (!strcmp(cmd, "homeall") && (!a1 || strcmp(a1, "fresh") || argc == 2) &&
             pick(a1 && strcmp(a1, "fresh") ? a1 : NULL, sel)) {
    // "fresh": as if nothing were saved, for a saved limit known to be wrong (hand open and empty).
    const bool fresh = (a1 && !strcmp(a1, "fresh")) || (a2 && !strcmp(a2, "fresh"));
    each(cmd, sel, false, op_homeall, fresh);
    sweep_next();
  } else if (!strcmp(cmd, "park") && pick(a1, sel)) {
    each(cmd, sel, false, op_park, 0);
  } else if (!strcmp(cmd, "poses")) {
    for (int p = 0; p < POSES; ++p) print_pose(p);
    say("OK poses");
  } else if (!strcmp(cmd, "pose") && find_pose(a1) >= 0 && argc == 2) {
    act_pose(from, find_pose(a1));
    say("OK pose");
  } else if (!strcmp(cmd, "pose") && find_pose(a1) >= 0 && argc == 3 && !strcmp(a2, "here")) {
    const int p = find_pose(a1);
    for (const Servo *s = servos; s < servos + COUNT; ++s)
      settings.pose[p][s->index] = s->link != LINK_OFFLINE && s->ax.homed ? s->ax.theta : NAN;
    print_pose(p);
    say("OK pose (save to keep it)");
  } else if (!strcmp(cmd, "pose") && find_pose(a1) >= 0 && argc == 2 + COUNT) {
    const int p = find_pose(a1);
    float values[COUNT];
    for (int i = 0; i < COUNT; ++i) {
      if (!strcmp(argv[2 + i], "-")) values[i] = NAN;
      else if (number(argv[2 + i], &v) && v >= 0 && v <= 3600) values[i] = v * DEG;
      else return say("ERR pose <name> <deg|-> <deg|-> <deg|->");
    }
    memcpy(settings.pose[p], values, sizeof values);
    print_pose(p);
    say("OK pose (save to keep it)");
  } else if (!strcmp(cmd, "buzz") && (!a1 || (!strcmp(a1, "low") && !a2))) {
    // To feel the patterns: the start-up one, or low battery's. Not in help.
    if (a1) buzz(BUZZ_LOW, LEN(BUZZ_LOW), BUZZ_HZ, BUZZ_DUTY, "low battery (test)");
    else buzz(BUZZ_STARTUP, LEN(BUZZ_STARTUP), BUZZ_HZ, BUZZ_DUTY, "the hand is up (test)");
    say("OK buzz");
  } else if (!strcmp(cmd, "buzz") && argc == 4) {
    // buzz <Hz> <duty %> <ms>: one, to find what can be felt. Not in help.
    static uint16_t one[1];
    float hz, pct, ms;
    if (!number(a1, &hz) || !number(a2, &pct) || !number(argv[3], &ms) || hz < 20 || hz > 250 || pct < 0 ||
        pct > BUZZ_MAX / 10 || ms < 50 || ms > 3000)
      return say("ERR buzz <20..250 Hz> <0..%d %%> <50..3000 ms>", BUZZ_MAX / 10);
    one[0] = (uint16_t)ms;
    char why[48];
    snprintf(why, sizeof why, "%.1f Hz, %.0f %%, %.0f ms (test)", (double)(settings.rate_hz / 2 / buzz_half(hz)),
             (double)pct, (double)ms);
    buzz(one, 1, hz, lroundf(pct * 10), why);
    say("OK buzz");
  } else if (!strcmp(cmd, "word") && a1) {
    if (!act_word(a1, from)) return say("ERR word: %s has no action", a1);
    say("OK word");
  } else if (!strcmp(cmd, "voice") && on_off(a1, &v)) {
    settings.in_voice = v;
    say("OK voice %s", v ? "on" : "off (still listening and reporting, not acting)");
  } else if (!strcmp(cmd, "emg") && on_off(a1, &v)) {
    if (v && !settings.in_emg) hi_emg_reset(&emg);
    settings.in_emg = v;
    say("OK emg %s", !v                                   ? "off"
                     : hi_emg_calibrated(&settings.emg) ? "on"
                                                        : "on (not calibrated: set emg_relax and emg_clench)");
  } else if (!strcmp(cmd, "emg") && !a1) {
    say("# emg %s: %s (pin %u)", settings.in_emg ? "on" : "off", emg_text(), EMG_PIN);
    say("OK emg");
  } else if (!strcmp(cmd, "hall") && on_off(a1, &v)) {
    settings.in_hall = v;
    hall_following = hall_armed = false;
    hall_wait = WAIT_MEET;
    if (v) hall_retry_at = millis();
    say("OK hall %s", v ? "on" : "off");
  } else if (!strcmp(cmd, "hall") && a1 && (!strcmp(a1, "open") || !strcmp(a1, "closed"))) {
    if (!hall_present || !hall.init) return say("ERR hall %s: no reading (hall on, sensor connected?)", a1);
    *(!strcmp(a1, "open") ? &settings.hall.b_open : &settings.hall.b_closed) = hall.b;
    hall_following = hall_armed = false;
    hall_wait = WAIT_MEET;
    say("# hall: %s is |B| = %.2f mT (open %.2f, closed %.2f); save to keep it", a1, (double)hall.b,
        (double)settings.hall.b_open, (double)settings.hall.b_closed);
    say("OK hall %s", a1);
  } else if (!strcmp(cmd, "hall") && a1 && !strcmp(a1, "xyz") && !a2) {
    // The last reading for plots (test/hw/hall_plot.py): X, Y, Z, |B| and the filtered |B|, mT.
    if (!hall_present) return say("ERR hall xyz: no sensor (hall on, connected?)");
    const float *b = hall_xyz;
    say("OK hall xyz %.3f %.3f %.3f %.3f %.3f", (double)b[0], (double)b[1], (double)b[2],
        sqrt((double)b[0] * b[0] + (double)b[1] * b[1] + (double)b[2] * b[2]), (double)hall.b);
  } else if (!strcmp(cmd, "hall") && a1 && !strcmp(a1, "fake") && a2) {
    const bool was_fake = hall_fake >= 0;
    if (!strcmp(a2, "off")) hall_fake = -1;
    else if (number(a2, &v) && v >= 0 && v <= 100) hall_fake = v / 100;
    else return say("ERR hall fake <percent 0..100>|off");
    // From the sensor to the PC or back the closure jumps: the elbow takes the hand again where they meet.
    if (was_fake != (hall_fake >= 0)) {
      hall_following = hall_armed = false;
      hall_wait = WAIT_MEET;
    }
    say("OK hall fake %s", hall_fake >= 0 ? a2 : "off (the sensor again)");
  } else if (!strcmp(cmd, "hall") && !a1) {
    say("# hall %s: %s, |B| %.2f mT, open %.2f, closed %.2f, closure %ld %%%s", settings.in_hall ? "on" : "off",
        hall_present ? "sensor found" : "no sensor", (double)hall.b, (double)settings.hall.b_open,
        (double)settings.hall.b_closed, lroundf(hall.closure * 100),
        hall_wait == WAIT_HELD       ? ", held until another command"
        : hall_following             ? ", following"
        : hall_wait == WAIT_BENT     ? ", waiting for the elbow fully bent"
        : hall_wait == WAIT_STRAIGHT ? ", waiting for the elbow fully straight"
                                     : "");
    if (hall_fake >= 0) say("# hall fake %ld %%: the elbow reads that instead of the sensor (hall fake off)", lroundf(hall_fake * 100));
    say("OK hall");
  } else if (!strcmp(cmd, "set") && a1 && number(a2, &v)) {
    const Param *p = find_param(a1);
    if (!p) return say("ERR set: unknown name (get lists them)");
    const bool whole = v == (float)lroundf(v);
    if (v < p->lo || v > p->hi || (p->kind != KIND_FLOAT && !whole) || (p->kind == KIND_SIGN && v == 0)) {
      return say("ERR set %s: %g %s is outside %g..%g%s", p->name, (double)v, p->unit, (double)p->lo, (double)p->hi,
                 p->kind == KIND_SIGN ? " (1 or -1)" : p->kind != KIND_FLOAT ? " (whole)" : "");
    }
    if (p->value == &settings.duty_sign && any_active()) return say("ERR set duty_sign: free all servos first");
    // EMG on, or new lines: nothing fires until the level was below emg_relax.
    if ((p->value == &settings.in_emg && v && !settings.in_emg) || p->value == &settings.emg.clench ||
        p->value == &settings.emg.relax)
      hi_emg_reset(&emg);
    *p->value = v / p->scale;
    if (p->value == &settings.rate_hz) control_timer_period(period_us());
    detector.threshold = settings.voice_threshold;
    print_param(p);
    say("OK set");
  } else if (!strcmp(cmd, "get")) {
    if (a1) {
      const Param *p = find_param(a1);
      if (!p) return say("ERR get: unknown name");
      print_param(p);
    } else {
      for (size_t i = 0; i < LEN(PARAMS); ++i) print_param(&PARAMS[i]);
    }
    say("OK get");
  } else if (!strcmp(cmd, "save")) {
    if (any_active()) return say("ERR save: free all servos first (writing flash pauses everything)");
    save_settings();
    from_eeprom = true;
    say("OK save");
  } else if (!strcmp(cmd, "load")) {
    if (any_active()) return say("ERR load: free all servos first");
    int8_t dir[COUNT];
    memcpy(dir, settings.dir, sizeof dir);
    if (!load_settings()) return say("ERR load: no valid settings in EEPROM");
    apply_settings(dir);
    control_timer_period(period_us());
    from_eeprom = true;
    say("OK load");
  } else if (!strcmp(cmd, "defaults")) {
    if (any_active()) return say("ERR defaults: free all servos first");
    int8_t dir[COUNT];
    memcpy(dir, settings.dir, sizeof dir);
    default_settings();
    apply_settings(dir);
    control_timer_period(period_us());
    from_eeprom = false;
    say("OK defaults (built-in settings; save to make them stick)");
  } else if (!strcmp(cmd, "log") && number(a1, &v) && v >= 0 && v == (float)lroundf(v)) {
    log_every = v;
    say("OK log %lu", (unsigned long)log_every);
  } else if (!strcmp(cmd, "wdtest")) {
    if (any_active()) return say("ERR wdtest: free all servos first");
    say("# hanging now, control interrupt included; the watchdog should reset the Teensy within %lu ms",
        (unsigned long)WATCHDOG_MS);
    usb_serial_flush();
    for (;;) {
    }
  } else {
    say("ERR unknown command or bad arguments (help)");
  }
}

static void handle_line(char *text, int from) {
  char *argv[6];
  int argc = 0;
  for (char *tok = strtok(text, " \t"); tok && argc < 6; tok = strtok(NULL, " \t")) {
    for (char *c = tok; *c; ++c) *c = tolower((unsigned char)*c);
    argv[argc++] = tok;
  }
  if (!argc) return;
  const uint32_t saved = control_lock();
  command(argc, argv, from);
  control_unlock(saved);
}

static void read_usb(void) {
  while (usb_serial_available()) {
    const char c = usb_serial_read();
    if (c == '\n' || c == '\r') {
      if (line_overflow) say("ERR line too long");
      else if (line_len) {
        line[line_len] = '\0';
        handle_line(line, FROM_USB);
      }
      line_len = 0;
      line_overflow = false;
    } else if (line_len < sizeof(line) - 1) {
      line[line_len++] = c;
    } else {
      line_overflow = true;
    }
  }
}

// With autostart, servos with a saved closing direction come under control after power-up, so the
// inputs work without the PC. When the springs can't open the hand by themselves (tension < 0), the
// hand must be open and empty at power-up: autostart 1 runs homeall (finds each closed stop again),
// autostart 2 only takes here as open, with the saved closed limit and spring table (a servo
// without them still gets homeall). Otherwise: home (the springs open the hand).
// Each servo starts once it answers and the supply is up (power_good()): with only the Teensy's USB
// plugged in, it waits.
static void autostart(void) {
  if (!settings.autostart) return;
  for (Servo *s = servos; s < servos + COUNT; ++s) s->auto_pending = settings.dir[s->index] != 0;
}

// Every servo that answers reads at least MIN_SERVO_VOLTS10, and has for POWER_SETTLE_MS. Its lowest
// reading (0.1 V) in *lowest, 0 if none answers.
static uint32_t power_good_since = 0;  // millis() + 1 when it got good, 0 = not good
static bool power_good(uint32_t ms, uint8_t *lowest) {
  uint8_t low = 255;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->link != LINK_OFFLINE && s->voltage < low) low = s->voltage;
  }
  if (lowest) *lowest = low == 255 ? 0 : low;
  if (low == 255 || low < MIN_SERVO_VOLTS10) {
    power_good_since = 0;
    return false;
  }
  if (!power_good_since) power_good_since = ms + 1;
  return ms + 1 - power_good_since >= POWER_SETTLE_MS;
}

// autostart's servos that answer, once the supply is good. In loop(), inside a control lock.
static bool reported_no_power = false;
static void autostart_step(uint32_t ms) {
  bool pending = false;
  for (const Servo *s = servos; s < servos + COUNT; ++s) pending |= s->auto_pending;
  if (!pending) return;
  uint8_t low;
  if (!power_good(ms, &low)) {
    if (!reported_no_power && low) {
      say("# autostart: waiting for the servo supply (%u.%u V, needs %u.%u): main power off?", low / 10, low % 10,
          MIN_SERVO_VOLTS10 / 10, MIN_SERVO_VOLTS10 % 10);
      reported_no_power = true;
      request_frame();
    }
    return;
  }
  if (reported_no_power) {
    say("# autostart: servo supply %u.%u V; starting", low / 10, low % 10);
    reported_no_power = false;
    request_frame();
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!s->auto_pending || s->link == LINK_OFFLINE) continue;
    s->auto_pending = false;
    if (P->tension < 0 && settings.autostart >= 2 && s->ax.theta_max > 0 && s->ax.table.span > 0) {
      const char *why = activate(s);
      if (why) {
        home_say(s, "M%u: autostart: %s", s->id, why);
        continue;
      }
      // With an open angle the encoder says where the finger is, and it opens from there; without
      // one, here is open (the hand must be open at power-up). Out of its stroke (a tendon that
      // slipped, a servo swapped), it isn't trusted: torque off, check hand.
      const float at = open_theta(s);
      if (!isnan(at) && (at < -OPEN_SLACK || at > s->ax.theta_max + OPEN_SLACK)) {
        free_servo(s);
        s->check_hand = true;
        home_say(s, "M%u: quick start: the encoder puts it %.1f deg from open, outside 0..%.1f (a tendon slipped?): "
                 "not started; open the hand, homeall and save", s->id, at / DEG, s->ax.theta_max / DEG);
        continue;
      }
      hc_set_zero(&s->ax, theta_raw(s) - (isnan(at) ? 0 : at), 1);
      if (isnan(at)) {
        hc_open(&s->ax);
        home_say(s, "M%u: quick start: here is open (no open angle saved: homeall and save), closed limit %.1f deg "
                 "(saved); ready", s->id, s->ax.theta_max / DEG);
      } else {
        if (at > OPEN_NEAR) hc_release(&s->ax, P);
        else hc_open(&s->ax);
        home_say(s, "M%u: quick start: %.1f deg from open by the encoder, closed limit %.1f deg (saved); %s", s->id,
                 at / DEG, s->ax.theta_max / DEG, at > OPEN_NEAR ? "opening; ready" : "ready");
      }
    } else if (P->tension < 0) {
      const char *why = start_homing(s);
      if (why) home_say(s, "M%u: autostart: %s", s->id, why);
      s->fresh = false;
    } else if (!activate(s)) {
      hc_home(&s->ax);
    }
  }
}

static void setup(void) {
  usb_init();
  led_init();
  default_settings();
  from_eeprom = load_settings();
  for (int i = 0; i < COUNT; ++i) {
    servos[i].id = IDS[i];
    servos[i].index = i;
    servos[i].acks_writes = true;
    hc_init(&servos[i].ax);
    if (!connect(&servos[i])) servos[i].retry_at = millis() + RETRY_MS;
  }
  autostart();
  i2c_init(I2C_BUS4, EPD_BUS_HZ);
  gfx_init(&screen, screen_buffer, EPD_VISIBLE_COLUMNS, EPD_ROWS);
  i2c_init(HALL_BUS, 400000);
  tmag.write = tmag_write;
  tmag.read = tmag_read;
  tmag.ctx = (void *)(intptr_t)HALL_BUS;
  tmag.addr = HI_TMAG_ADDR;
  hi_hall_reset(&hall);
  hi_emg_reset(&emg);
  adc_init();
  kws_stream_reset(&stream);
  kws_detector_init(&detector);
  kws_wake_init(&wake);
  detector.threshold = settings.voice_threshold;
  // Start recording after the servos are set up: saving settings can take ~100 ms per servo.
  audio_init();
  last_frame = millis() - FRAME_MS;  // first frame right away
  esp_written_us = micros() - ESP_GAP_US;
  load_start = millis();
  loop_ms = millis();
  isr_ms = millis();
  start_watchdog();
  control_timer_start(control_isr, period_us());
}

static void loop(void) {
  const uint32_t ms = millis();
  loop_ms = ms;
  if (ms - isr_ms < ISR_ALIVE_MS) watchdog_feed();  // both running
  read_usb();
  uint32_t saved = control_lock();
  for (Servo *s = servos; s < servos + COUNT; ++s) report_events(s);
  autostart_step(ms);
  sweep_next();
  homing_done();
  startup_buzz(ms);
  update_buzz(ms);
  if (hand_action() != drawn_action || elbow_state() != drawn_elbow) request_frame();  // the screen is behind
  control_unlock(saved);
  drain_log();
  if (usb_serial_connected() != host_connected) {
    host_connected = usb_serial_connected();
    if (host_connected) {
      line_len = 0;  // bytes left from the last console are no command
      line_overflow = false;
      say_to = TO_USB;  // the console's greeting: the phone had its own (and its text ring would overflow)
      say("# del2 v%s; settings %s", VERSION, from_eeprom ? "from EEPROM" : "built-in (none saved)");
      for (const Servo *s = servos; s < servos + COUNT; ++s) {
        if (found_in_pwm & 1 << s->index)
          say("# M%u was in PWM mode when it connected: zero duty, then it held by itself", s->id);
      }
      const char *cause = reset_cause();
      if (cause) say("# last reset: %s", cause);
      static char crash[200];  // the last reset was a fault: where (startup.c; addr2line names the function)
      static bool crashed;
      if (!crashed) crashed = crash_report(crash, sizeof crash);
      if (crashed) say("# last reset: %s", crash);
      help();
      if (screen_link.reported) report_link();
      saved = control_lock();
      for (const Servo *s = servos; s < servos + COUNT; ++s) {
        if (s->home_note[0]) say("# last homeall: %s", s->home_note);
      }
      if (startup_buzz_at) say("# buzz: at start-up, %.1f s after the reset", (startup_buzz_at - 1) / 1000.0f);
      reported_no_power = false;  // autostart says again if it is waiting for the supply
      info();
      control_unlock(saved);
      say_to = TO_USB | TO_PHONE;
    }
  }
  if (host_connected && ms - last_status >= STATUS_MS) {
    last_status = ms;
    print_status();
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {  // at most one retry per pass: it can block ~3 ms (70 ms saving settings)
    if (s->link != LINK_OFFLINE || (int32_t)(ms - s->retry_at) < 0) continue;
    saved = control_lock();
    s->retry_at = ms + RETRY_MS;
    if (connect(s)) {
      s->reported_failure = false;
    } else if (!s->reported_failure) {
      say("# M%u: not answering; retrying every %lu s", s->id, (unsigned long)(RETRY_MS / 1000));
      s->reported_failure = true;
    }
    control_unlock(saved);
    break;
  }
  update_hall(ms);
  update_emg();
  listen();
  update_led();
  update_link(millis());  // before the screen: the phone's streams queue little, a frame can wait
  update_screen(millis());
}

// Zero duty to the servos first: one left in PWM mode by a reset (a fault, the watchdog) stops
// right away instead of keeping its last duty until it connects.
int main(void) {
  servo_bus_init();
  bus_ready = true;
  send_zero_duties();
  (void)reset_cause();  // read and clear why the chip reset, before anything else could reset it
  setup();
  for (;;) loop();
}
