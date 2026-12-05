// Testbed: monitors everything, moves a servo only when told (testbed/README.md, which is also the
// protocol). Built from the same drivers and libraries as del2 (src/main.c): make testbed.
//
// Per servo a control mode (ctl): free (torque off), pos (the servo's own position control), duty
// (open loop, PWM mode) or imp (del2's law, lib/handctl, not homed). Torque is turned on only by the
// pos, imp and duty commands, and only with the servo supply up (>= 6.0 V).
//
// Timing as del2: the control cycle (read the servos, waves, goals or duties, one SYNC_WRITE, the
// torque-enable check, EMG) runs in a 500 Hz timer interrupt; loop() does USB, the telemetry lines,
// the hall sensor, the voice network, the display. What both use (servo state, settings, the bus)
// loop() touches only inside control_lock().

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
#include "epd_link.h"
#include "gfx.h"
#include "fonts/FreeSansBold9pt7b.h"
#include "handctl.h"
#include "handin.h"
#include "i2c.h"
#include "kws.h"
#include "servo_bus.h"
#include "usb_serial.h"

#if !defined(KWS_WAKE_CLASS) || KWS_WAKE_CLASS < 0
#error "the testbed needs the commands vocabulary (a wake word: lib/kws/kws_labels.h)"
#endif

#define PI 3.1415926535897932384626433832795
#define LEN(a) (sizeof(a) / sizeof((a)[0]))

// ---- Settings ---------------------------------------------------------------
#define VERSION "1"
#define COUNT 3
static const uint8_t IDS[COUNT] = {1, 2, 3};
#define COUNTS_PER_TURN 4096
#define RAD_PER_COUNT ((float)(2 * PI / COUNTS_PER_TURN))
#define DEG_PER_COUNT (360.0f / COUNTS_PER_TURN)
#define DEG ((float)(PI / 180))
#define TO_DEG ((float)(180 / PI))
#define RATE_HZ 500
#define PERIOD_US (1000000 / RATE_HZ)
#define NATIVE_LIMIT 30000
#define CURRENT_LIMIT_MA 1500  // servo's own cut-off (backstop)
#define TRIP_DELAY 10          // x10 ms
#define MA_PER_UNIT 6.5f       // register 69
#define MIN_VOLTS10 60         // torque on only from 6.0 V (register 62)
#define GOAL_EVERY 5           // pos: cycles between goal writes, at least
#define AUX_EVERY 10           // cycles between reads of registers 33..49 (one servo in turn)
#define RETRY_MS 1000          // how often to look for offline servos
#define MAX_MISSES 5           // failed reads in a row before "offline"
#define WATCHDOG_MS 100        // 0 = off
#define ISR_ALIVE_MS 50        // loop() feeds the watchdog only if the control ran this recently...
#define LOOP_ALIVE_MS 1000     // ...and the control interrupt only if loop() ran this recently

// Hall sensor (TMAG5273) and EMG.
#define HALL_BUS I2C_BUS4  // as wired: with the display (pins 24/25, other address)
#define HALL_PINS "24/25"
#define HALL_MS 10
#define HALL_RETRY_MS 2000
#define TMAG_T_CONFIG 0x07  // bit 0: temperature channel on
#define TMAG_T_MSB 0x10     // T, X, Y, Z: 16-bit two's complement, MSB first

// Screen.
#define FRAME_MS 2000          // live: a frame every 2 s
#define MIN_FRAME_MS 1000      // a requested frame this long after the last one shown, at the soonest
#define PACKET_MS 4            // one display packet (~2 ms of I2C) this often
#define FULL_REFRESH_EVERY 60  // frames; a full refresh clears ghosting
#define SCREEN_ROTATION 1  // as del2: upside down from the hand env's 3, as the panel is mounted
#define LINK_RETRIES 2  // per packet, then the frame is dropped

// ---- STS memory table -------------------------------------------------------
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
  REG_GOAL = 42,
  REG_PWM = 44,  // mode 2: duty, 0..1000 in 0.1 %, bit 10 = direction
  REG_GOAL_SPEED = 46,
  REG_TORQUE_LIMIT = 48,
  REG_LOCK = 55,
  REG_POSITION = 56,
  REG_SPEED = 58,
  REG_LOAD = 60,
  REG_VOLTAGE = 62,
  REG_TEMPERATURE = 63,
  REG_STATUS = 65,
  REG_MOVING = 66,
  REG_CURRENT = 69,
};
enum { MODE_POSITION = 0, MODE_PWM = 2 };
enum { BLOCK_START = REG_POSITION, BLOCK_LEN = 71 - BLOCK_START };  // 56..70
enum { AUX_START = REG_MODE, AUX_LEN = 50 - AUX_START };            // 33..49
#define R_LEN 40                                                    // registers 0..39, the R line

// EEPROM settings checked when a servo connects, as del2: the mode is switched in RAM only (lock
// stays 1).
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

// Settings (not saved): lib/handctl's parameters and the testbed's own.
static hc_params params;
static hc_params *const P = &params;
static float duty_limit = 0.5f;  // duty mode's |duty| limit, fraction
static float stream_hz = 20;     // S, H, A, D lines per second
static float voice_threshold = 0.7f;

// ---- Servos -----------------------------------------------------------------
enum { CTL_FREE, CTL_POS, CTL_DUTY, CTL_IMP };
static const char *const CTL_NAMES[] = {"free", "pos", "duty", "imp"};
enum { WAVE_OFF, WAVE_SINE, WAVE_SQUARE, WAVE_TRIANGLE };
static const char *const WAVE_NAMES[] = {"off", "sine", "square", "triangle"};

// What the control interrupt did that loop() reports.
enum { NOTE_OFFLINE = 1, NOTE_RELEASED = 2, NOTE_RUNAWAY = 4 };

typedef struct {
  uint8_t id, index;
  bool online;
  uint8_t ctl;  // CTL_*
  bool acks_writes;
  bool reported_failure;
  bool tracking;
  uint8_t misses;
  uint32_t retry_at;
  int32_t native, unwrapped;  // position as reported, and tracked across turns
  int32_t zero;               // counts: unwrapped - zero is the position
  // Registers 56..70.
  int32_t speed, load, current_raw;  // decoded: counts/s, 0.1 %, 6.5 mA units
  uint8_t voltage, temperature, status, moving;
  // Registers 33..49 (one servo every AUX_EVERY cycles); -1 = not read yet.
  int16_t mode_reg, torque_reg;
  int32_t goal_reg, goal_speed_reg, torque_limit_reg;
  uint8_t regs[R_LEN];  // 0..39 as read when it connected
  float target;         // deg
  float duty_cmd;       // duty mode: fraction, + toward + position
  int16_t duty;         // native duty last written
  bool goal_due;        // pos: the target changed since the last goal write
  uint8_t since_goal;   // pos: cycles since the last goal write
  uint8_t wave;         // WAVE_*
  float center, amp, period, phase;  // deg, deg, s, s
  uint32_t reads, fails;
  hc_axis ax;
  uint8_t notes;  // NOTE_* not yet reported
  uint8_t released_status, released_temp;
  int32_t released_ma;
} Servo;

static Servo servos[COUNT];
static bool host_connected = false;
static volatile uint32_t isr_ms = 0, loop_ms = 0;  // when each last ran (watchdog)
static uint32_t last_cycle_us = 0, cycle_count = 0;
static uint32_t overruns = 0;
static uint32_t cyc_sum_us = 0, cyc_n = 0, cyc_max_us = 0;  // since the last S line
static uint32_t emg_sum = 0, emg_n = 0;
static uint16_t emg_min = 0xFFFF, emg_max = 0;
static int aux_next = 0;
static uint32_t dropped = 0;
static uint32_t log_every = 0;    // cycles per L line, 0 = off
static uint8_t found_in_pwm = 0;  // servos found in PWM mode when they connected (bit per servo)
static char line[160];
static size_t line_len = 0;
static bool line_overflow = false;

static float theta_raw(const Servo *s) { return s->unwrapped * RAD_PER_COUNT; }
static float pos_deg(const Servo *s) { return (s->unwrapped - s->zero) * DEG_PER_COUNT; }
// What S and L lines call ref: imp the ramp, pos the target, else the position.
static float ref_deg(const Servo *s) {
  return s->ctl == CTL_IMP ? s->ax.ref * TO_DEG : s->ctl == CTL_POS ? s->target : pos_deg(s);
}
static int32_t duty_permille(const Servo *s) { return s->ctl == CTL_DUTY || s->ctl == CTL_IMP ? -s->duty : 0; }
static int32_t supply_ma(const Servo *s) { return lroundf(abs(s->current_raw) * MA_PER_UNIT); }
static int32_t sign_magnitude(uint16_t value, uint16_t sign_bit) {
  const int32_t magnitude = value & (sign_bit - 1);
  return value & sign_bit ? -magnitude : magnitude;
}
static long clampl(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }

// ---- USB output: never blocks -----------------------------------------------
// A line that doesn't fit in the USB buffers right now is dropped and counted. loop() only.
static void send(const char *text, size_t n) {
  if (!host_connected) return;
  if (usb_serial_write_room() < (int)n) {
    ++dropped;
    return;
  }
  usb_serial_write(text, (int)n);
}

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
  send(b, n);
}

// A decimal integer at b; returns its length (the S and L lines, without printf).
static int put_uint(char *b, uint32_t u) {
  char t[10];
  int n = 0, k = 0;
  do t[n++] = '0' + u % 10;
  while (u /= 10);
  while (n) b[k++] = t[--n];
  return k;
}

static int put_int(char *b, int32_t v) {
  if (v >= 0) return put_uint(b, v);
  b[0] = '-';
  return 1 + put_uint(b + 1, -(uint32_t)v);
}

static int put_hex(char *b, const uint8_t *data, int n) {
  static const char HEX[] = "0123456789ABCDEF";
  for (int i = 0; i < n; ++i) {
    b[2 * i] = HEX[data[i] >> 4];
    b[2 * i + 1] = HEX[data[i] & 15];
  }
  return 2 * n;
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

// The servo's own position control: acceleration and speed from the accel and speed settings,
// goal (sign-magnitude, bit 15), time 0.
static bool write_goal(const Servo *s, int32_t goal) {
  if (goal > NATIVE_LIMIT || goal < -NATIVE_LIMIT) return false;
  const uint16_t g = goal < 0 ? (uint16_t)-goal | 0x8000 : (uint16_t)goal;
  const long a = clampl(lroundf(P->accel / RAD_PER_COUNT / 100), 1, 254);
  const long v = clampl(lroundf(P->move_speed / RAD_PER_COUNT), 1, 32767);
  const uint8_t b[7] = {(uint8_t)a, g & 0xFF, g >> 8, 0, 0, v & 0xFF, v >> 8};
  return servo_write(s->id, REG_ACCELERATION, b, 7, s->acks_writes) == 1;
}

// pos: the native goal for the target, a step from where the servo is now in its own frame (its
// multi-turn count drifts; ours is unwrapped).
static int32_t goal_for(const Servo *s, float deg) {
  return s->native + lroundf(deg / DEG_PER_COUNT - (s->unwrapped - s->zero));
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
  s->speed = sign_magnitude(WORD_AT(REG_SPEED), 0x8000);
  s->load = sign_magnitude(WORD_AT(REG_LOAD), 0x400);
  s->current_raw = sign_magnitude(WORD_AT(REG_CURRENT), 0x8000);
  s->voltage = BYTE_AT(REG_VOLTAGE);
  s->temperature = BYTE_AT(REG_TEMPERATURE);
  s->status = BYTE_AT(REG_STATUS);
  s->moving = BYTE_AT(REG_MOVING);
#undef BYTE_AT
#undef WORD_AT
  s->ax.theta = theta_raw(s) - s->ax.zero;
  return true;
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

// pos: the servo's own position control, holding where it is (mode 0). The goal is written before
// and after enabling: these servos can ignore a goal written in another state.
static void own_hold(Servo *s) {
  hc_off(&s->ax);
  s->duty = 0;
  s->duty_cmd = 0;
  write_reg(s, REG_PWM, 0, 2);
  write_goal(s, s->native);
  write_reg(s, REG_MODE, MODE_POSITION, 1);
  write_reg(s, REG_TORQUE_ENABLE, 1, 1);
  write_goal(s, s->native);
  s->ctl = CTL_POS;
  s->wave = WAVE_OFF;
  s->target = pos_deg(s);
  s->goal_due = false;
  s->since_goal = 0;
}

// free: torque off, back in position mode.
static void free_servo(Servo *s) {
  hc_off(&s->ax);
  s->duty = 0;
  s->duty_cmd = 0;
  write_reg(s, REG_PWM, 0, 2);
  write_reg(s, REG_TORQUE_ENABLE, 0, 1);
  write_reg(s, REG_MODE, MODE_POSITION, 1);
  s->ctl = CTL_FREE;
  s->wave = WAVE_OFF;
}

// duty or imp: PWM mode at zero duty; imp holds where it is.
static void activate(Servo *s, uint8_t ctl) {
  write_reg(s, REG_PWM, 0, 2);  // in position mode this is the move time; 0 is harmless
  write_reg(s, REG_MODE, MODE_PWM, 1);
  write_reg(s, REG_TORQUE_ENABLE, 1, 1);
  s->duty = 0;
  s->duty_cmd = 0;
  if (ctl == CTL_IMP) hc_activate(&s->ax, theta_raw(s));
  else hc_off(&s->ax);
  s->ctl = ctl;
  s->wave = WAVE_OFF;
  s->target = pos_deg(s);
}

static void print_r(const Servo *s) {
  char b[100];
  int n = snprintf(b, sizeof b, "R %u ", s->id);
  n += put_hex(b + n, s->regs, R_LEN);
  b[n++] = '\n';
  send(b, n);
}

// Brings a servo online. A servo still in PWM mode (the Teensy reset during a run) gets zero duty,
// then its own hold (pos); otherwise pos if its torque is on (holding by itself), else free.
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
  hc_init(&s->ax);
  hc_set_zero(&s->ax, s->zero * RAD_PER_COUNT, 0);
  s->ax.theta = theta_raw(s) - s->ax.zero;
  s->ctl = CTL_FREE;
  s->wave = WAVE_OFF;
  s->duty = 0;
  s->duty_cmd = 0;
  if (was_pwm) {
    own_hold(s);
    found_in_pwm |= 1 << s->index;
  }
  const int torque = servo_read_byte(s->id, REG_TORQUE_ENABLE);
  if (servo_read(s->id, 0, s->regs, R_LEN) != R_LEN || torque < 0) {
    s->ctl = CTL_FREE;  // offline is free; the next try finds its torque on: pos
    return false;
  }
  s->torque_reg = torque;
  if (torque == 1 && s->ctl == CTL_FREE) {
    s->ctl = CTL_POS;
    s->target = pos_deg(s);
    s->goal_due = false;
    s->since_goal = GOAL_EVERY;
  }
  s->online = true;
  s->misses = 0;
  say("# M%u online (%u.%u V, %u C), %s%s", s->id, s->voltage / 10, s->voltage % 10, s->temperature,
      CTL_NAMES[s->ctl], was_pwm ? " (was in PWM mode: zero duty, now holding by itself)" : "");
  print_r(s);
  return true;
}

// ---- Control cycle (the control interrupt) ----------------------------------
// Log records, from the interrupt to loop() (one producer, one consumer).
typedef struct {
  int32_t ctl, pos, target, ref, duty, ma, i_meas;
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
    LogServo *l = &r->s[s->index];
    l->ctl = s->ctl;
    l->pos = lroundf(pos_deg(s) * 100);
    l->target = lroundf(s->target * 100);
    l->ref = lroundf(ref_deg(s) * 100);
    l->duty = duty_permille(s);
    l->ma = supply_ma(s);
    l->i_meas = s->ctl == CTL_IMP ? lroundf(s->ax.i_meas * 1000) : 0;
  }
  __asm__ volatile("" ::: "memory");  // the record is complete before loop() can see it
  log_head = log_head + 1;
}

static void go_offline(Servo *s, uint32_t now) {
  hc_off(&s->ax);
  s->duty = 0;
  s->duty_cmd = 0;
  s->ctl = CTL_FREE;
  s->wave = WAVE_OFF;
  s->online = false;
  s->tracking = false;
  s->retry_at = now + RETRY_MS;
  s->notes |= NOTE_OFFLINE;
}

// Registers 33..49. Torque enable 0 while the servo should be driven: it released torque by
// itself (overcurrent or overload alarm, or it lost power and came back): free.
static void read_aux(Servo *s) {
  uint8_t b[AUX_LEN];
  if (servo_read(s->id, AUX_START, b, AUX_LEN) != AUX_LEN) return;
#define AUX(reg) b[(reg) - AUX_START]
#define AUX_WORD(reg) (uint16_t)(AUX(reg) | AUX((reg) + 1) << 8)
  s->mode_reg = AUX(REG_MODE);
  s->torque_reg = AUX(REG_TORQUE_ENABLE);
  s->goal_reg = sign_magnitude(AUX_WORD(REG_GOAL), 0x8000);
  s->goal_speed_reg = AUX_WORD(REG_GOAL_SPEED);
  s->torque_limit_reg = AUX_WORD(REG_TORQUE_LIMIT);
#undef AUX
#undef AUX_WORD
  if (s->torque_reg != 0 || s->ctl == CTL_FREE) return;
  free_servo(s);
  s->released_status = s->status;
  s->released_temp = s->temperature;
  s->released_ma = supply_ma(s);
  s->notes |= NOTE_RELEASED;
}

static float wave_shape(uint8_t wave, float x) {  // x: 0..1 of a period
  switch (wave) {
    case WAVE_SINE: return sinf(2 * (float)PI * x);
    case WAVE_SQUARE: return x < 0.5f ? 1 : -1;
    case WAVE_TRIANGLE: return x < 0.25f ? 4 * x : x < 0.75f ? 2 - 4 * x : 4 * x - 4;
  }
  return 0;
}

static void write_duties(void) {
  uint8_t ids[COUNT], data[2 * COUNT];
  uint8_t n = 0;
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    // Offline servos too (duty 0): one may still hear writes. In position mode, register 44 is the move time.
    if (s->online && s->ctl != CTL_DUTY && s->ctl != CTL_IMP) continue;
    const uint16_t raw = encode_duty(s->duty);
    ids[n] = s->id;
    data[2 * n] = raw & 0xFF;
    data[2 * n + 1] = raw >> 8;
    ++n;
  }
  if (n) servo_sync_write(ids, n, REG_PWM, data, 2);
}

static void cycle(uint32_t now, float dt) {
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!s->online) continue;
    if (read_feedback(s)) {
      s->misses = 0;
      ++s->reads;
    } else {
      ++s->fails;
      if (++s->misses >= MAX_MISSES) go_offline(s, millis());
    }
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!s->wave || (s->ctl != CTL_POS && s->ctl != CTL_IMP)) continue;
    s->phase += dt;
    while (s->phase >= s->period) s->phase -= s->period;
    s->target = s->center + s->amp * wave_shape(s->wave, s->phase / s->period);
    if (s->ctl == CTL_POS) s->goal_due = true;
    else hc_move(&s->ax, P, s->target * DEG);
  }
  bool wrote = false;  // one goal write per cycle
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->ctl == CTL_POS) {
      if (s->since_goal < GOAL_EVERY) ++s->since_goal;
      if (s->goal_due && s->since_goal >= GOAL_EVERY && !wrote) {
        wrote = true;
        s->since_goal = 0;
        s->goal_due = !write_goal(s, goal_for(s, s->target));
      }
    } else if (s->ctl == CTL_IMP && !s->misses) {  // a missed read keeps the last duty
      const float i = abs(s->current_raw) * MA_PER_UNIT * 1e-3f;
      const float u = hc_step(&s->ax, P, theta_raw(s), i, HC_I_SUPPLY, s->voltage * 0.1f, dt);
      s->duty = clampl(-lroundf(u * 1000), -1000, 1000);
    } else if (s->ctl == CTL_DUTY) {
      s->duty = -lroundf(fmaxf(-duty_limit, fminf(duty_limit, s->duty_cmd)) * 1000);
    }
  }
  write_duties();
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (hc_take_events(&s->ax) & HC_EV_RUNAWAY) {
      own_hold(s);
      s->notes |= NOTE_RUNAWAY;
    }
  }
  if (cycle_count % AUX_EVERY == 0) {
    for (int k = 0; k < COUNT; ++k) {
      Servo *s = &servos[aux_next];
      aux_next = (aux_next + 1) % COUNT;
      if (s->online) {
        read_aux(s);
        break;
      }
    }
  }
  const uint16_t emg = adc_read(ADC_PIN38);
  emg_sum += emg;
  ++emg_n;
  if (emg < emg_min) emg_min = emg;
  if (emg > emg_max) emg_max = emg;
  if (log_every && cycle_count % log_every == 0) push_log(now);
  ++cycle_count;
}

static void control_isr(void) {
  const uint32_t now = micros();
  const float dt = last_cycle_us ? (now - last_cycle_us) * 1e-6f : PERIOD_US * 1e-6f;
  if (last_cycle_us && now - last_cycle_us > PERIOD_US + PERIOD_US / 2) ++overruns;  // a tick was missed
  last_cycle_us = now;
  cycle(now, dt);
  const uint32_t took = micros() - now;
  cyc_sum_us += took;
  ++cyc_n;
  if (took > cyc_max_us) cyc_max_us = took;
  isr_ms = millis();
  if (millis() - loop_ms < LOOP_ALIVE_MS) watchdog_feed();
}

// ---- Settings: names --------------------------------------------------------
typedef struct {
  const char *name;
  float *value;  // internal units
  float scale;   // shown = internal * scale
  const char *unit;
  float lo, hi;  // shown units
} Param;
static const Param PARAMS[] = {
    {"speed", &params.move_speed, TO_DEG, "deg/s", 1, 250},
    {"accel", &params.accel, TO_DEG, "deg/s^2", 10, 5000},
    {"k", &params.k, 1, "N*m/A", 0.05f, 5},
    {"r", &params.r, 1, "ohm", 0.2f, 20},
    {"ke", &params.ke, 1, "V*s/rad", 0.05f, 10},
    {"i_kp", &params.i_kp, 1, "duty/A", 0, 2},
    {"i_ki", &params.i_ki, 1, "duty/(A*s)", 0, 200},
    {"i_max", &params.i_max, 1, "A", 0.1f, 2.4f},
    {"i_hard", &params.i_hard, 1, "A", 0.1f, 2.5f},
    {"i_min_duty", &params.i_min_duty, 100, "%", 1, 50},
    {"i_lag", &params.i_lag, 1000, "ms", 0, 50},
    {"vel_tau", &params.vel_tau, 1000, "ms", 0, 100},
    {"duty_max", &params.duty_max, 100, "%", 5, 100},
    {"imp_k", &params.imp_k, 1, "N*m/rad", 0, 20},
    {"imp_b", &params.imp_b, 1, "N*m*s/rad", 0, 5},
    {"imp_ki", &params.imp_ki, 1, "N*m/(rad*s)", 0, 50},
    {"imp_i_max", &params.imp_i_max, 1, "N*m", 0, 1.5f},
    {"imp_deadband", &params.imp_deadband, TO_DEG, "deg", 0, 10},
    {"tension", &params.tension, 1, "N*m", -2.5f, 0.3f},
    {"runaway_speed", &params.runaway_speed, TO_DEG, "deg/s", 30, 1000},
    {"runaway_time", &params.runaway_time, 1000, "ms", 5, 1000},
    {"duty_limit", &duty_limit, 100, "%", 1, 100},
    {"stream", &stream_hz, 1, "Hz", 1, 100},
    {"voice_threshold", &voice_threshold, 1, "", 0.3f, 0.95f},
};

static const Param *find_param(const char *name) {
  for (size_t i = 0; i < LEN(PARAMS); ++i) {
    if (!strcmp(PARAMS[i].name, name)) return &PARAMS[i];
  }
  return NULL;
}

static void print_param(const Param *p) { say("P %s %g %s", p->name, (double)(*p->value * p->scale), p->unit); }

// ---- Watchdog (board.c: RTWDOG / WDOG3, 32 kHz clock) -----------------------
static bool watchdog_on = false;

static void start_watchdog(void) {
  if (!WATCHDOG_MS) return;
  watchdog_on = watchdog_start(WATCHDOG_MS);
}

// ---- Chip temperature (TEMPMON, as the Teensy core's tempmon.c) -------------
static float hot_c, hot_count, room_count;  // the factory calibration (OCOTP)
static int32_t chip_c10 = 0;

static void chip_temp_init(void) {
  CCM_CCGR2 |= CCM_CCGR2_OCOTP_CTRL(3);
  const uint32_t cal = HW_OCOTP_ANA1;
  hot_c = cal & 0xFF;
  hot_count = (cal >> 8) & 0xFFF;
  room_count = (cal >> 20) & 0xFFF;
  TEMPMON_TEMPSENSE0 &= ~1u;  // powered up
  TEMPMON_TEMPSENSE1 = 3;     // a measurement every 3 ticks of the 32 kHz clock
  TEMPMON_TEMPSENSE0 |= 2u;   // measuring
}

// The latest finished measurement; the last value until there is one.
static void read_chip_temp(void) {
  const uint32_t t = TEMPMON_TEMPSENSE0;
  if (!(t & 4) || room_count == hot_count) return;
  const float n = (t >> 8) & 0xFFF;
  chip_c10 = lroundf(10 * (hot_c - (n - hot_count) * (hot_c - 25) / (room_count - hot_count)));
}

// ---- Events from the control interrupt --------------------------------------
static void report_notes(void) {
  const uint32_t saved = control_lock();
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    const uint8_t notes = s->notes;
    s->notes = 0;
    if (notes & NOTE_OFFLINE)
      say("# M%u offline: %u failed reads in a row; free, retrying every %lu s", s->id, MAX_MISSES,
          (unsigned long)(RETRY_MS / 1000));
    if (notes & NOTE_RELEASED)
      say("# M%u released torque by itself (status 0x%02X, %ld mA, %u C): free", s->id, s->released_status,
          (long)s->released_ma, s->released_temp);
    if (notes & NOTE_RUNAWAY)
      say("# M%u moved faster than %.0f deg/s for %.0f ms: stopped, holding by itself (pos)", s->id,
          (double)(P->runaway_speed * TO_DEG), (double)(P->runaway_time * 1000));
  }
  control_unlock(saved);
}

// L <us> then per servo ctl,pos x100,target x100,ref x100,duty permille,mA,i_meas mA.
static void drain_log(void) {
  while (log_tail != log_head) {
    __asm__ volatile("" ::: "memory");  // read the record only after seeing it published
    const LogRecord *r = &log_ring[log_tail % LOG_RING];
    char b[300];
    int n = 2;
    memcpy(b, "L ", 2);
    n += put_uint(b + n, r->t);
    for (int i = 0; i < COUNT; ++i) {
      const int32_t *v = &r->s[i].ctl;
      for (int j = 0; j < 7; ++j) {
        b[n++] = j ? ',' : ' ';
        n += put_int(b + n, v[j]);
      }
    }
    b[n++] = '\n';
    __asm__ volatile("" ::: "memory");
    log_tail = log_tail + 1;
    send(b, n);
  }
}

// ---- Hall sensor ------------------------------------------------------------
static hi_tmag tmag;
static bool hall_found = false, hall_reported = false;
static uint8_t hall_misses = 0;
static uint32_t hall_last_ms = 0, hall_retry_at = 0, hall_reads = 0, hall_errors = 0;
static int32_t hall_ut[3], hall_c10;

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

static void update_hall(uint32_t ms) {
  if (!hall_found) {
    if ((int32_t)(ms - hall_retry_at) < 0) return;
    hall_retry_at = ms + HALL_RETRY_MS;
    static const uint8_t t_on = 0x01;
    int r = hi_tmag_init(&tmag);
    if (!r && tmag_write(tmag.ctx, tmag.addr, TMAG_T_CONFIG, &t_on, 1)) r = -1;
    if (!r) {
      hall_found = true;
      hall_reported = false;
      hall_misses = 0;
      say("# hall: TMAG5273 (x%d) found at 0x%02X on pins %s", tmag.version, tmag.addr, HALL_PINS);
    } else if (!hall_reported) {
      hall_reported = true;
      say("# hall: no TMAG5273 at 0x%02X on pins %s (%s); retrying every %lu s", tmag.addr, HALL_PINS,
          r == -1 ? "no answer" : "something else answered", (unsigned long)(HALL_RETRY_MS / 1000));
    }
    return;
  }
  if (ms - hall_last_ms < HALL_MS) return;
  hall_last_ms = ms;
  uint8_t d[8];
  if (tmag.read(tmag.ctx, tmag.addr, TMAG_T_MSB, d, 8)) {
    ++hall_errors;
    if (++hall_misses >= 5) {
      hall_found = false;
      hall_retry_at = ms + HALL_RETRY_MS;
      say("# hall: the sensor stopped answering; retrying every %lu s", (unsigned long)(HALL_RETRY_MS / 1000));
    }
    return;
  }
  ++hall_reads;
  hall_misses = 0;
  hall_c10 = lroundf(10 * (25 + ((int16_t)(d[0] << 8 | d[1]) - 17508) / 60.1f));
  for (int i = 0; i < 3; ++i) hall_ut[i] = lroundf((int16_t)(d[2 + 2 * i] << 8 | d[3 + 2 * i]) * tmag.mt_per_lsb * 1000);
}

// ---- Voice ------------------------------------------------------------------
// Microphone: both I2S channels, summed for the network (the mic's L/R pin may float).
static kws_stream_t stream;
static kws_detector_t detector;
static kws_wake_t wake;
static float window[KWS_NFRAMES * KWS_NMEL];
static float probs[KWS_NCLASSES];
static bool voice_on = true;
static int since_infer = 0;
static const char *heard = NULL;  // last command word, for the screen
static uint32_t last_infer_cycles = 0, max_infer_cycles = 0;
static uint64_t busy_cycles = 0;
static uint32_t load_start = 0;
static float load_pct = 0;
static uint64_t level_l = 0, level_r = 0;  // sums of squares since the last A line
static uint32_t level_n = 0, level_peak = 0;

static float us_of(uint32_t c) { return c / (F_CPU / 1e6f); }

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
  float score = 0;
  const int k = kws_detect(&detector, probs, snr, &score);
  const int event = kws_wake_step(&wake, &detector, k);
  last_infer_cycles = cycles() - c0;
  if (last_infer_cycles > max_infer_cycles) max_infer_cycles = last_infer_cycles;
  busy_cycles += last_infer_cycles;
  char b[200];
  int n = snprintf(b, sizeof b, "V %lu %ld %d %ld %d", (unsigned long)millis(), lroundf(snr * 10), k,
                   lroundf(score * 1000), event);
  for (int i = 0; i < KWS_NCLASSES; ++i) {
    b[n++] = ' ';
    n += put_int(b + n, lroundf(probs[i] * 1000));
  }
  b[n++] = '\n';
  send(b, n);
  switch (event) {
    case KWS_EV_WAKE:
      say("# voice: %s p=%.2f snr=%.0f -> listening for %.0f s", kws_labels[k], (double)score, (double)snr,
          (double)(wake.window * KWS_INFER_EVERY * KWS_HOP / (float)KWS_SR));
      break;
    case KWS_EV_COMMAND:
      heard = kws_labels[wake.word];
      blinks_left = 6;
      blink_at = millis();
      say("# voice: %s p=%.2f snr=%.0f", heard, (double)score, (double)snr);
      break;
    case KWS_EV_IGNORED:
      say("# voice: %s p=%.2f snr=%.0f -> ignored (say \"%s\" first)", kws_labels[wake.word], (double)score,
          (double)snr, kws_labels[KWS_WAKE_CLASS]);
      break;
    case KWS_EV_TIMEOUT:
      say("# voice: no command; asleep");
      break;
  }
}

// The microphone blocks recorded since the last call: levels for the A line and, with voice on,
// lib/kws, with a network run every KWS_INFER_EVERY feature frames (160 ms).
static void listen(void) {
  static int16_t l[AUDIO_BLOCK], r[AUDIO_BLOCK];
  for (;;) {
    const uint32_t c0 = cycles();
    if (!audio_read(l, r)) break;
    uint64_t sl = 0, sr = 0;  // a block's squares: up to 128 x 2^30
    uint32_t peak = level_peak;
    for (int i = 0; i < AUDIO_BLOCK; i++) {
      const int32_t a = l[i], b = r[i];
      sl += a * a;
      sr += b * b;
      if ((uint32_t)abs(a) > peak) peak = abs(a);
      if ((uint32_t)abs(b) > peak) peak = abs(b);
    }
    level_l += sl;
    level_r += sr;
    level_n += AUDIO_BLOCK;
    level_peak = peak;
    if (!voice_on) continue;
    for (int i = 0; i < AUDIO_BLOCK; i++) {
      float y;
      if (kws_push48k(&stream, (l[i] + r[i]) / 32768.0f, &y)) since_infer += kws_push16k(&stream, y);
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

// ---- Screen -----------------------------------------------------------------
// The testbed draws its own picture and sends it to the display's ESP32 over I2C, as del2.
typedef struct {
  uint8_t frame;
  int16_t next;  // next packet to send; -1 when idle
  uint8_t flags;
  uint8_t retries;
  uint16_t since_full;
  bool answering;
  bool reported;  // a frame went out or failed: answering means something
  uint8_t error;
} ScreenLink;
enum { CONTENT_OFF, CONTENT_LIVE, CONTENT_PATTERN };
static const char *const CONTENT_NAMES[] = {"off", "live", "pattern"};
static uint8_t screen_buffer[EPD_FRAME_BYTES];  // the panel's RAM image: 250 rows of 122 (16 bytes of) pixels
static uint8_t shown[EPD_FRAME_BYTES];          // the last frame shown, for the F dump
static gfx_t screen;
#define INK 1
#define PAPER 0
static ScreenLink screen_link = {.next = -1};
static uint8_t content = CONTENT_LIVE;
static uint32_t last_frame = 0, last_shown = 0, last_packet = 0;  // frame started, last frame shown, packet
static bool frame_wanted = false, full_wanted = false, any_shown = false;
static uint8_t shown_frame = 0;
static uint32_t frames_ok = 0, frames_failed = 0, packets = 0, packet_max_us = 0;
static int dump_at = -1;  // F line to send next; -1 none

static void print_aligned(int16_t left, int16_t width, int16_t y, const char *text, bool right) {
  int16_t x1, y1;
  uint16_t w, h;
  gfx_text_bounds(&screen, text, 0, y, &x1, &y1, &w, &h);
  gfx_set_cursor(&screen, (right ? left + width - (int16_t)w : left + (width - (int16_t)w) / 2) - x1, y);
  gfx_print(&screen, text);
}

#define BAR_HEIGHT 13
#define ROW_TOP 15
#define ROW_HEIGHT 31
#define FOOTER_TOP (ROW_TOP + COUNT * ROW_HEIGHT)

// Bar "BRAZO TESTBED" and uptime; a row per servo: "M1 IMP", position, "> target", volts; a footer
// with |B| and the last heard word.
static void draw_live(uint32_t now) {
  struct {
    bool online;
    uint8_t ctl, volts;
    float pos, target;
    int32_t duty;
  } v[COUNT];
  const uint32_t saved = control_lock();
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    v[s->index].online = s->online;
    v[s->index].ctl = s->ctl;
    v[s->index].volts = s->voltage;
    v[s->index].pos = pos_deg(s);
    v[s->index].target = s->target;
    v[s->index].duty = duty_permille(s);
  }
  control_unlock(saved);
  char text[48];
  gfx_set_rotation(&screen, SCREEN_ROTATION);
  gfx_fill_screen(&screen, PAPER);
  gfx_set_text_wrap(&screen, false);
  gfx_set_font(&screen, NULL);  // built-in 6 x 8 font: y is the top
  const int16_t width = screen.width;

  gfx_fill_rect(&screen, 0, 0, width, BAR_HEIGHT, INK);
  gfx_set_text_color(&screen, PAPER);
  gfx_set_cursor(&screen, 3, 3);
  gfx_print(&screen, "BRAZO TESTBED");
  const uint32_t up = now / 1000;
  snprintf(text, sizeof text, "%lu:%02lu:%02lu", (unsigned long)(up / 3600), (unsigned long)(up / 60 % 60),
           (unsigned long)(up % 60));
  print_aligned(0, width - 3, 3, text, true);

  static const char *const SHORT[] = {"FREE", "POS", "DUTY", "IMP"};
  gfx_set_text_color(&screen, INK);
  for (int i = 0; i < COUNT; ++i) {
    const int16_t y = ROW_TOP + i * ROW_HEIGHT;
    gfx_set_font(&screen, NULL);
    snprintf(text, sizeof text, "M%u %s", IDS[i], v[i].online ? SHORT[v[i].ctl] : "OFF");
    gfx_set_cursor(&screen, 3, y + 11);
    gfx_print(&screen, text);
    if (v[i].online) {
      if (v[i].ctl == CTL_POS || v[i].ctl == CTL_IMP) snprintf(text, sizeof text, "> %.1f", (double)v[i].target);
      else if (v[i].ctl == CTL_DUTY) snprintf(text, sizeof text, "duty %.1f%%", v[i].duty / 10.0);
      else text[0] = '\0';
      gfx_set_cursor(&screen, 128, y + 11);
      gfx_print(&screen, text);
      snprintf(text, sizeof text, "%u.%uV", v[i].volts / 10, v[i].volts % 10);
      print_aligned(0, width - 3, y + 11, text, true);
      snprintf(text, sizeof text, fabsf(v[i].pos) < 1000 ? "%.1f" : "%.0f", (double)v[i].pos);
    } else {
      snprintf(text, sizeof text, "--");
    }
    gfx_set_font(&screen, &FreeSansBold9pt7b);  // y is the baseline
    print_aligned(50, 70, y + 21, text, true);
    gfx_hline(&screen, 0, y + ROW_HEIGHT - 1, width, INK);
  }
  gfx_set_font(&screen, NULL);
  if (hall_found) {
    const float b = sqrtf((float)hall_ut[0] * hall_ut[0] + (float)hall_ut[1] * hall_ut[1] + (float)hall_ut[2] * hall_ut[2]);
    snprintf(text, sizeof text, "|B| %.2f mT   heard: %s", (double)(b / 1000), heard ? heard : "-");
  } else {
    snprintf(text, sizeof text, "|B| --   heard: %s", heard ? heard : "-");
  }
  gfx_set_cursor(&screen, 3, FOOTER_TOP + 3);
  gfx_print(&screen, text);
}

// Border, filled corner squares labelled TL TR BL BR, a 40 x 40 checkerboard, the frame number and
// "UP ^" at the top: for checking orientation and the link.
static void draw_pattern(uint8_t frame) {
  char text[48];
  gfx_set_rotation(&screen, SCREEN_ROTATION);
  gfx_fill_screen(&screen, PAPER);
  gfx_set_text_wrap(&screen, false);
  gfx_set_font(&screen, NULL);
  gfx_set_text_color(&screen, INK);
  const int16_t w = screen.width, h = screen.height, sq = 14;
  gfx_hline(&screen, 0, 0, w, INK);
  gfx_hline(&screen, 0, h - 1, w, INK);
  gfx_vline(&screen, 0, 0, h, INK);
  gfx_vline(&screen, w - 1, 0, h, INK);
  gfx_fill_rect(&screen, 2, 2, sq, sq, INK);
  gfx_fill_rect(&screen, w - 2 - sq, 2, sq, sq, INK);
  gfx_fill_rect(&screen, 2, h - 2 - sq, sq, sq, INK);
  gfx_fill_rect(&screen, w - 2 - sq, h - 2 - sq, sq, sq, INK);
  gfx_set_cursor(&screen, 4 + sq, 5);
  gfx_print(&screen, "TL");
  gfx_set_cursor(&screen, w - 4 - sq - 12, 5);
  gfx_print(&screen, "TR");
  gfx_set_cursor(&screen, 4 + sq, h - 13);
  gfx_print(&screen, "BL");
  gfx_set_cursor(&screen, w - 4 - sq - 12, h - 13);
  gfx_print(&screen, "BR");
  print_aligned(0, w, 4, "UP ^", false);
  const int16_t x0 = (w - 40) / 2, y0 = (h - 40) / 2;
  for (int i = 0; i < 8; ++i) {
    for (int j = 0; j < 8; ++j) {
      if ((i + j) % 2 == 0) gfx_fill_rect(&screen, x0 + 5 * i, y0 + 5 * j, 5, 5, INK);
    }
  }
  snprintf(text, sizeof text, "TESTBED PATTERN #%u", frame);
  print_aligned(0, w, y0 + 48, text, false);
}

static void report_link(void) {
  if (screen_link.answering) say("# display: connected");
  else
    say("# display: no answer at I2C 0x%02X on pins 24/25 (Wire error %u)", EPD_ADDRESS, screen_link.error);
}

static void set_answering(bool answering, uint8_t error) {
  screen_link.error = error;
  if (answering == screen_link.answering && screen_link.reported) return;
  screen_link.answering = answering;
  screen_link.reported = true;
  report_link();
}

static void start_frame(void) {
  const bool full = !screen_link.answering || full_wanted || screen_link.since_full >= FULL_REFRESH_EVERY;
  full_wanted = false;
  screen_link.flags = full ? EPD_FLAG_FULL_REFRESH : 0;
  ++screen_link.frame;
  screen_link.next = 0;
  screen_link.retries = 0;
}

static void send_screen_packet(void) {
  if (screen_link.next < 0) return;
  uint8_t packet[EPD_PACKET_BYTES];
  const size_t n = epd_packet(screen_buffer, screen_link.frame, screen_link.next, screen_link.flags, packet);
  const uint32_t t0 = micros();
  const uint8_t error = i2c_write(I2C_BUS4, EPD_ADDRESS, packet, n, true);
  const uint32_t took = micros() - t0;
  if (took > packet_max_us) packet_max_us = took;
  ++packets;
  if (error == I2C_OK) {
    screen_link.retries = 0;
    if (++screen_link.next <= EPD_CHUNKS) return;
    screen_link.next = -1;
    screen_link.since_full = screen_link.flags & EPD_FLAG_FULL_REFRESH ? 0 : screen_link.since_full + 1;
    last_shown = millis();
    memcpy(shown, screen_buffer, sizeof shown);
    shown_frame = screen_link.frame;
    any_shown = true;
    ++frames_ok;
    if (dump_at > 0) dump_at = 0;  // a dump in progress starts again with the new frame
    set_answering(true, 0);
    return;
  }
  // 2 or 3: not acknowledged. 4: bus stuck or timed out (up to 50 ms per attempt): don't retry.
  if (error != I2C_OTHER && ++screen_link.retries <= LINK_RETRIES) return;
  screen_link.next = -1;
  ++frames_failed;
  set_answering(false, error);
}

static void update_screen(uint32_t ms) {
  if (screen_link.next < 0) {
    if (content == CONTENT_OFF) return;
    // The panel takes ~1 s to refresh: a requested frame waits that long after the last one.
    if ((content == CONTENT_LIVE && ms - last_frame >= FRAME_MS) || (frame_wanted && ms - last_shown >= MIN_FRAME_MS)) {
      last_frame = ms;
      frame_wanted = false;
      if (content == CONTENT_LIVE) draw_live(ms);
      else draw_pattern(screen_link.frame + 1);
      start_frame();
    }
  } else if (ms - last_packet >= PACKET_MS) {
    last_packet = ms;
    send_screen_packet();
  }
}

// One F line of the frame dump per pass, when the USB buffers have room: F lines are not dropped.
static void dump_frame(void) {
  if (dump_at < 0) return;
  if (!host_connected) {
    dump_at = -1;
    return;
  }
  char b[8 + 2 * EPD_CHUNK_BYTES + 8];
  int n;
  if (dump_at < EPD_CHUNKS) {
    n = snprintf(b, sizeof b, "F %u %d ", shown_frame, dump_at);
    n += put_hex(b + n, shown + dump_at * EPD_CHUNK_BYTES, EPD_CHUNK_BYTES);
  } else {
    n = snprintf(b, sizeof b, "F %u end", shown_frame);
  }
  b[n++] = '\n';
  if (usb_serial_write_room() < n) return;
  usb_serial_write(b, n);
  if (++dump_at > EPD_CHUNKS) dump_at = -1;
}

// ---- Telemetry: S, H, A, D --------------------------------------------------
static uint32_t loops_per_s = 0, loop_count = 0, loop_count_at = 0;

static long db10(double mean_sq) { return mean_sq > 0 ? lround(100 * log10(mean_sq / (32768.0 * 32768.0))) : -1200; }

static void print_telemetry(uint32_t ms) {
  enum { FIELDS = 27 };
  int32_t f[COUNT][FIELDS];
  uint32_t sum, n, max, emg_s, emg_k, over;
  uint16_t lo, hi;
  const uint32_t saved = control_lock();
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    const hc_axis *a = &s->ax;
    const bool imp = s->ctl == CTL_IMP;
    int32_t *v = f[s->index];
    v[0] = s->id;
    v[1] = s->online;
    v[2] = s->ctl;
    v[3] = lroundf(pos_deg(s) * 100);
    v[4] = lroundf(s->target * 100);
    v[5] = lroundf(ref_deg(s) * 100);
    v[6] = lroundf(s->speed * DEG_PER_COUNT * 10);
    v[7] = duty_permille(s);
    v[8] = s->load;
    v[9] = supply_ma(s);
    v[10] = s->voltage;
    v[11] = s->temperature;
    v[12] = s->status;
    v[13] = s->moving;
    v[14] = s->torque_reg;
    v[15] = s->mode_reg;
    v[16] = s->goal_reg;
    v[17] = s->goal_speed_reg;
    v[18] = s->torque_limit_reg;
    v[19] = imp ? (int32_t)a->mode : -1;
    v[20] = imp ? lroundf(a->i_ref * 1000) : 0;
    v[21] = imp ? lroundf(a->i_meas * 1000) : 0;
    v[22] = imp ? lroundf(a->tau * 1000) : 0;
    v[23] = s->wave;
    v[24] = s->reads;
    v[25] = s->fails;
    v[26] = s->native;
  }
  sum = cyc_sum_us, n = cyc_n, max = cyc_max_us, over = overruns;
  emg_s = emg_sum, emg_k = emg_n, lo = emg_min, hi = emg_max;
  cyc_sum_us = cyc_n = cyc_max_us = 0;
  emg_sum = emg_n = 0;
  emg_min = 0xFFFF;
  emg_max = 0;
  control_unlock(saved);

  read_chip_temp();
  char b[1280];
  const int32_t head[] = {n ? (sum + n / 2) / n : 0, max, over, dropped, chip_c10, loops_per_s,
                          emg_k ? (int32_t)((emg_s + emg_k / 2) / emg_k) : -1, emg_k ? lo : -1, emg_k ? hi : -1};
  int k = 2;
  memcpy(b, "S ", 2);
  k += put_uint(b + k, ms);
  for (size_t i = 0; i < LEN(head); ++i) {
    b[k++] = ' ';
    k += put_int(b + k, head[i]);
  }
  for (int i = 0; i < COUNT; ++i) {
    for (int j = 0; j < FIELDS; ++j) {
      b[k++] = j ? ',' : ' ';
      k += put_int(b + k, f[i][j]);
    }
  }
  b[k++] = '\n';
  send(b, k);

  say("H %lu %d %ld %ld %ld %ld %lu %lu %d", (unsigned long)ms, hall_found, (long)hall_ut[0], (long)hall_ut[1],
      (long)hall_ut[2], (long)hall_c10, (unsigned long)hall_reads, (unsigned long)hall_errors, tmag.version);

  const double samples = level_n ? level_n : 1;
  say("A %lu %ld %ld %ld %ld %lu %d %d %ld %ld", (unsigned long)ms, db10(level_l / samples), db10(level_r / samples),
      db10((double)level_peak * level_peak), lroundf(stream.noise_db * 10), (unsigned long)audio_dropped(), voice_on,
      wake.awake, lroundf(load_pct * 10), lroundf(us_of(last_infer_cycles)));
  level_l = level_r = 0;
  level_n = level_peak = 0;

  say("D %lu %d %u %u %u %lu %lu %lu %lu %ld %d", (unsigned long)ms,
      screen_link.reported ? screen_link.answering : -1, screen_link.error, content, screen_link.frame,
      (unsigned long)frames_ok, (unsigned long)frames_failed, (unsigned long)packets, (unsigned long)packet_max_us,
      any_shown ? (long)(ms - last_shown) : -1L, screen_link.next >= 0);
}

// ---- Commands (loop(), inside a control lock) -------------------------------
static void help(void) {
  say("# testbed v%s commands, one per line; [s] = 1, 2, 3 or all (none = all), <s> required:", VERSION);
  say("# free [s] | pos [s] (own position control, holding here) | imp [s] (del2's law, holding here)");
  say("# duty <s> <percent> (open loop, -100..100, clamped to duty_limit)");
  say("# go <s> <deg> | by <s> <deg> | stop [s] | zero [s] (here is 0)");
  say("# wave <s> <sine|square|triangle> <amp deg> <period s> | wave <s> off");
  say("# set <name> <value> | get [name] | log <n> (L line every n cycles, 0 off)");
  say("# voice on|off | disp live|pattern|off|now|full | frame (F lines: the last frame shown)");
  say("# reg <s> <first> [count] (read registers) | hall (look for the sensor again) | info | help");
}

static void info(void) {
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (s->online) print_r(s);
  }
  for (size_t i = 0; i < LEN(PARAMS); ++i) print_param(&PARAMS[i]);
  say("# testbed v%s, %d Hz, overruns %lu, dropped lines %lu, log lost %lu, watchdog %s, chip %.1f C", VERSION,
      RATE_HZ, (unsigned long)overruns, (unsigned long)dropped, (unsigned long)log_lost, watchdog_on ? "on" : "off",
      chip_c10 / 10.0);
  for (const Servo *s = servos; s < servos + COUNT; ++s) {
    if (!s->online) {
      say("# M%u offline; retrying every %lu s", s->id, (unsigned long)(RETRY_MS / 1000));
      continue;
    }
    say("# M%u online, %s, at %.2f deg (native %ld, zero %ld), target %.2f, %u.%u V, %u C, status 0x%02X%s", s->id,
        CTL_NAMES[s->ctl], (double)pos_deg(s), (long)s->native, (long)s->zero, (double)s->target, s->voltage / 10,
        s->voltage % 10, s->temperature, s->status,
        found_in_pwm & 1 << s->index ? "; was in PWM mode when it connected" : "");
  }
  if (hall_found) say("# hall: TMAG5273 (x%d) at 0x%02X on pins %s", tmag.version, tmag.addr, HALL_PINS);
  else say("# hall: no TMAG5273 at 0x%02X on pins %s; retrying every %lu s", tmag.addr, HALL_PINS,
           (unsigned long)(HALL_RETRY_MS / 1000));
  say("# voice %s: %s %s, run %.0f us (max %.0f), CPU %.1f %%, threshold %.2f%s", voice_on ? "on" : "off",
      kws_model_arch, kws_model_int8 ? "int8" : "float", (double)us_of(last_infer_cycles),
      (double)us_of(max_infer_cycles), (double)load_pct, (double)detector.threshold, kws_error ? ", NETWORK ERROR" : "");
  say("# display: %s, %s", CONTENT_NAMES[content],
      !screen_link.reported ? "nothing sent yet" : screen_link.answering ? "answering" : "no answer");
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
static void each(const char *cmd, const bool sel[COUNT], const char *(*f)(Servo *s, float arg), float arg) {
  int ok = 0, tried = 0;
  for (Servo *s = servos; s < servos + COUNT; ++s) {
    if (!sel[s->index]) continue;
    ++tried;
    const char *why = f(s, arg);
    if (why) say("# M%u: %s", s->id, why);
    else ++ok;
  }
  if (ok) say("OK %s", cmd);
  else say("ERR %s: %s", cmd, tried ? "no servo accepted it" : "no servo selected");
}

// Torque goes on only with the servo supply up: a fresh reading of at least 6.0 V.
static const char *powered(Servo *s) {
  static char why[40];
  if (!s->online) return "offline";
  if (!read_feedback(s)) return "no answer";
  if (s->voltage >= MIN_VOLTS10) return NULL;
  snprintf(why, sizeof why, "no servo power (%u.%u V)", s->voltage / 10, s->voltage % 10);
  return why;
}

// What each() applies, per command.
static const char *op_free(Servo *s, float arg) {
  (void)arg;
  if (!s->online) return "offline";
  free_servo(s);
  return NULL;
}

static const char *op_pos(Servo *s, float arg) {
  (void)arg;
  const char *why = powered(s);
  if (!why) own_hold(s);
  return why;
}

static const char *op_imp(Servo *s, float arg) {
  (void)arg;
  const char *why = powered(s);
  if (!why) activate(s, CTL_IMP);
  return why;
}

static const char *op_duty(Servo *s, float duty) {
  if (s->ctl != CTL_DUTY) {
    const char *why = powered(s);
    if (why) return why;
    activate(s, CTL_DUTY);
  }
  s->duty_cmd = fmaxf(-duty_limit, fminf(duty_limit, duty));
  return NULL;
}

static bool goal_ok(const Servo *s, float deg) {
  const int32_t goal = goal_for(s, deg);
  return goal <= NATIVE_LIMIT && goal >= -NATIVE_LIMIT;
}

#define GOAL_RANGE "the goal would be outside +-30000 counts"

// pos or imp: the target, deg.
static const char *set_target(Servo *s, float deg) {
  if (s->ctl == CTL_POS) {
    if (!goal_ok(s, deg)) return GOAL_RANGE;
    s->target = deg;
    s->goal_due = true;
    return NULL;
  }
  const char *why = hc_move(&s->ax, P, deg * DEG);
  if (!why) s->target = deg;
  return why;
}

static const char *driven(const Servo *s) {
  if (!s->online) return "offline";
  if (s->ctl == CTL_FREE) return "free (pos or imp first)";
  if (s->ctl == CTL_DUTY) return "in duty mode (pos or imp first)";
  return NULL;
}

static const char *op_go(Servo *s, float deg) {
  const char *why = driven(s);
  if (why) return why;
  if (s->wave) {  // back to the center if the new target is refused
    s->wave = WAVE_OFF;
    set_target(s, s->center);
  }
  return set_target(s, deg);
}

// With a wave running, the wave's center moves.
static const char *op_by(Servo *s, float deg) {
  const char *why = driven(s);
  if (why) return why;
  if (s->wave) {
    if (s->ctl == CTL_POS && !(goal_ok(s, s->center + deg + s->amp) && goal_ok(s, s->center + deg - s->amp)))
      return GOAL_RANGE;
    s->center += deg;
    return NULL;
  }
  return set_target(s, s->target + deg);
}

static const char *op_stop(Servo *s, float arg) {
  (void)arg;
  if (!s->online) return "offline";
  s->wave = WAVE_OFF;
  if (s->ctl == CTL_POS) {
    s->target = pos_deg(s);
    s->goal_due = true;
  } else if (s->ctl == CTL_IMP) {
    hc_hold(&s->ax);
    s->target = s->ax.goal * TO_DEG;
  } else if (s->ctl == CTL_DUTY) {
    own_hold(s);
  }
  return NULL;
}

// Here is 0; the target moves with it, so the physical target stays.
static const char *op_zero(Servo *s, float arg) {
  (void)arg;
  if (!s->online) return "offline";
  const float shift = pos_deg(s);
  s->zero = s->unwrapped;
  s->target -= shift;
  s->center -= shift;
  hc_set_zero(&s->ax, theta_raw(s), 0);
  return NULL;
}

static uint8_t wave_kind;
static float wave_period;
static const char *op_wave(Servo *s, float amp) {
  const char *why = driven(s);
  if (why) return why;
  if (wave_kind == WAVE_OFF) {
    if (!s->wave) return NULL;
    s->wave = WAVE_OFF;
    return set_target(s, s->center);
  }
  const float center = s->wave ? s->center : s->target;
  if (s->ctl == CTL_POS && !(goal_ok(s, center + amp) && goal_ok(s, center - amp))) return GOAL_RANGE;
  s->center = center;
  s->wave = wave_kind;
  s->amp = amp;
  s->period = wave_period;
  s->phase = 0;
  return NULL;
}

static bool on_off(const char *tok, bool *v) {
  if (!tok) return false;
  if (!strcmp(tok, "on") || !strcmp(tok, "1")) *v = true;
  else if (!strcmp(tok, "off") || !strcmp(tok, "0")) *v = false;
  else return false;
  return true;
}

static const char *const COMMANDS[] = {"free", "pos", "imp", "duty", "go", "by", "stop", "zero", "wave", "set", "get",
                                       "log", "voice", "disp", "frame", "reg", "hall", "info", "help"};

// One command line, split into argv (lower case). Inside a control lock (handle_line()).
static void command(int argc, char **argv) {
  const char *cmd = argv[0];
  const char *a1 = argc > 1 ? argv[1] : NULL;
  const char *a2 = argc > 2 ? argv[2] : NULL;
  bool sel[COUNT], on;
  float v = 0, w = 1;  // w: reg's count when none is given

  if (!strcmp(cmd, "help")) {
    help();
    say("OK help");
  } else if (!strcmp(cmd, "info")) {
    info();
    say("OK info");
  } else if (!strcmp(cmd, "free") && pick(a1, sel)) {
    each(cmd, sel, op_free, 0);
  } else if (!strcmp(cmd, "pos") && pick(a1, sel)) {
    each(cmd, sel, op_pos, 0);
  } else if (!strcmp(cmd, "imp") && pick(a1, sel)) {
    each(cmd, sel, op_imp, 0);
  } else if (!strcmp(cmd, "stop") && pick(a1, sel)) {
    each(cmd, sel, op_stop, 0);
  } else if (!strcmp(cmd, "zero") && pick(a1, sel)) {
    each(cmd, sel, op_zero, 0);
  } else if (!strcmp(cmd, "duty") && a1 && pick(a1, sel) && number(a2, &v) && fabsf(v) <= 100) {
    each(cmd, sel, op_duty, v / 100);
  } else if (!strcmp(cmd, "go") && a1 && pick(a1, sel) && number(a2, &v)) {
    each(cmd, sel, op_go, v);
  } else if (!strcmp(cmd, "by") && a1 && pick(a1, sel) && number(a2, &v)) {
    each(cmd, sel, op_by, v);
  } else if (!strcmp(cmd, "wave") && a1 && pick(a1, sel) && a2 && !strcmp(a2, "off")) {
    wave_kind = WAVE_OFF;
    each(cmd, sel, op_wave, 0);
  } else if (!strcmp(cmd, "wave") && a1 && pick(a1, sel) && argc == 5 && number(argv[3], &v) && v >= 0 &&
             v <= 720 && number(argv[4], &w) && w >= 0.2f && w <= 60) {
    wave_kind = WAVE_OFF;
    for (int k = WAVE_SINE; k <= WAVE_TRIANGLE; ++k) {
      if (!strcmp(a2, WAVE_NAMES[k])) wave_kind = k;
    }
    if (!wave_kind) return say("ERR wave: sine, square, triangle or off");
    wave_period = w;
    each(cmd, sel, op_wave, v);
  } else if (!strcmp(cmd, "set") && a1 && number(a2, &v)) {
    const Param *p = find_param(a1);
    if (!p) return say("ERR set: unknown name (get lists them)");
    if (v < p->lo || v > p->hi)
      return say("ERR set: %s %g %s is outside %g..%g", p->name, (double)v, p->unit, (double)p->lo, (double)p->hi);
    *p->value = v / p->scale;
    detector.threshold = voice_threshold;
    if (p->value == &params.move_speed || p->value == &params.accel) {
      for (Servo *s = servos; s < servos + COUNT; ++s) s->goal_due |= s->ctl == CTL_POS;  // the new speed now
    }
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
  } else if (!strcmp(cmd, "log") && number(a1, &v) && v >= 0 && v <= 100000 && v == (float)lroundf(v)) {
    log_every = v;
    say("OK log %lu", (unsigned long)log_every);
  } else if (!strcmp(cmd, "voice") && on_off(a1, &on)) {
    if (on && !voice_on) {
      kws_stream_reset(&stream);
      since_infer = 0;
    }
    if (!on) kws_wake_init(&wake);  // asleep: the LED goes off
    voice_on = on;
    say("OK voice %s", on ? "on" : "off");
  } else if (!strcmp(cmd, "disp") && a1) {
    int k = -1;
    for (int i = 0; i < (int)LEN(CONTENT_NAMES); ++i) {
      if (!strcmp(a1, CONTENT_NAMES[i])) k = i;
    }
    if (k >= 0) {
      content = k;
      frame_wanted = k == CONTENT_PATTERN;  // a pattern is sent once
    } else if (!strcmp(a1, "now")) {
      if (content == CONTENT_OFF) return say("ERR disp: content is off (disp live or disp pattern)");
      frame_wanted = true;
    } else if (!strcmp(a1, "full")) {
      full_wanted = true;
    } else {
      return say("ERR disp: live, pattern, off, now or full");
    }
    say("OK disp %s", a1);
  } else if (!strcmp(cmd, "frame")) {
    if (!any_shown) return say("ERR frame: no frame shown yet");
    dump_at = 0;
    say("OK frame %u", shown_frame);
  } else if (!strcmp(cmd, "reg") && a1 && strcmp(a1, "all") && pick(a1, sel) && number(a2, &v) && v >= 0 &&
             v <= 255 && v == (int)v && (argc < 4 || number(argv[3], &w)) && w >= 1 && w <= 64 && w == (int)w && v + w <= 256) {
    const Servo *s = &servos[sel[0] ? 0 : sel[1] ? 1 : 2];
    uint8_t data[64];
    const int first = v, n = w;
    if (servo_read(s->id, first, data, n) != n) return say("ERR reg: no answer from M%u", s->id);
    char b[200];
    int k = 0;
    for (int i = 0; i < n; ++i) {
      b[k++] = ' ';
      k += put_hex(b + k, data + i, 1);
    }
    b[k] = '\0';
    say("# M%u reg %d+%d:%s", s->id, first, n, b);
    say("OK reg");
  } else if (!strcmp(cmd, "hall")) {
    hall_found = hall_reported = false;
    hall_retry_at = millis();
    say("OK hall");
  } else {
    for (size_t i = 0; i < LEN(COMMANDS); ++i) {
      if (!strcmp(cmd, COMMANDS[i])) return say("ERR %s: bad arguments (help)", cmd);
    }
    say("ERR %s: unknown command (help)", cmd);
  }
}

static void handle_line(char *text) {
  char *argv[6];
  int argc = 0;
  for (char *tok = strtok(text, " \t"); tok && argc < 6; tok = strtok(NULL, " \t")) {
    for (char *c = tok; *c; ++c) *c = tolower((unsigned char)*c);
    argv[argc++] = tok;
  }
  if (!argc) return;
  const uint32_t saved = control_lock();
  command(argc, argv);
  control_unlock(saved);
}

static void read_usb(void) {
  while (usb_serial_available()) {
    const char c = usb_serial_read();
    if (c == '\n' || c == '\r') {
      if (line_overflow) say("ERR line: too long (159 characters at most)");
      else if (line_len) {
        line[line_len] = '\0';
        handle_line(line);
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

// ---- setup, loop, main ------------------------------------------------------
static void setup(void) {
  usb_init();
  led_init();
  hc_default_params(P);
  P->tension = -1.2f;  // the torque is clamped to [tension, k i_max]: both ways
  for (int i = 0; i < COUNT; ++i) {
    Servo *s = &servos[i];
    s->id = IDS[i];
    s->index = i;
    s->acks_writes = true;
    s->mode_reg = s->torque_reg = -1;
    s->since_goal = GOAL_EVERY;
    hc_init(&s->ax);
    if (!connect(s)) s->retry_at = millis() + RETRY_MS;
  }
  i2c_init(I2C_BUS4, EPD_BUS_HZ);  // the display and the hall sensor (HALL_BUS)
  gfx_init(&screen, screen_buffer, EPD_VISIBLE_COLUMNS, EPD_ROWS);
  tmag.write = tmag_write;
  tmag.read = tmag_read;
  tmag.ctx = (void *)(intptr_t)HALL_BUS;
  tmag.addr = HI_TMAG_ADDR;
  adc_init();
  chip_temp_init();
  kws_stream_reset(&stream);
  kws_detector_init(&detector);
  kws_wake_init(&wake);
  detector.threshold = voice_threshold;
  // Start recording after the servos are set up: saving settings can take ~100 ms per servo.
  audio_init();
  last_frame = millis() - FRAME_MS;  // first frame right away
  load_start = loop_count_at = millis();
  loop_ms = millis();
  isr_ms = millis();
  start_watchdog();
  control_timer_start(control_isr, PERIOD_US);
}

static void loop(void) {
  const uint32_t ms = millis();
  loop_ms = ms;
  if (ms - isr_ms < ISR_ALIVE_MS) watchdog_feed();  // both running
  ++loop_count;
  if (ms - loop_count_at >= 1000) {
    loops_per_s = loop_count;
    loop_count = 0;
    loop_count_at = ms;
  }
  if (usb_serial_connected() != host_connected) {
    host_connected = usb_serial_connected();
    if (host_connected) {
      say("# testbed v%s: monitors everything, moves a servo only when told (testbed/README.md)", VERSION);
      static char crash[200];  // the last reset was a fault: where (startup.c; addr2line names the function)
      static bool crashed;
      if (!crashed) crashed = crash_report(crash, sizeof crash);
      if (crashed) say("# last reset: %s", crash);
      help();
      const uint32_t saved = control_lock();
      info();
      control_unlock(saved);
    }
  }
  read_usb();
  report_notes();
  drain_log();
  static uint32_t last_status = 0;  // also with no host: the sums per period start over
  if (ms - last_status >= (uint32_t)(1000 / stream_hz + 0.5f)) {
    last_status = ms;
    print_telemetry(ms);
  }
  for (Servo *s = servos; s < servos + COUNT; ++s) {  // at most one retry per pass: it can block ~3 ms (70 ms saving settings)
    if (s->online || (int32_t)(ms - s->retry_at) < 0) continue;
    const uint32_t saved = control_lock();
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
  listen();
  update_led();
  update_screen(millis());
  dump_frame();
}

// Zero duty to the servos first: one left in PWM mode by a reset (a fault, the watchdog) stops
// right away instead of keeping its last duty until it connects.
int main(void) {
  servo_bus_init();
  bus_ready = true;
  send_zero_duties();
  setup();
  for (;;) loop();
}
