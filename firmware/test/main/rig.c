// The shared test rig (rig.h).
#include "rig.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/hand_link.h"

uint64_t rig_us = 0;

// Variant B (RIG_VARIANT=B): power-up from variant A's saved settings (RIG_EEPROM_IN: autostart,
// tension < 0), the servo supply late (2 s), the display not answering until 6 s, M3 missing until
// 3 s with an EEPROM setting to fix, M2's motor wired the other way, the hall sensor gone at 15 s.
// Variant C (RIG_VARIANT=C): power-up from A's saved settings, A's servos without A's faults. M3's
// protection time doesn't stick until 2.5 s (configure() fails), M1 loses power for a moment at
// 9.5 s (torque off, no alarm) and doesn't acknowledge writes between 16 and 18 s; from 20 s it
// runs away (runaway_speed lowered): under torque, while parking, and during homeall.
// RIG_PHONE=1: the display's ESP32 has the phone link and a phone connects (the phone link section
// below), on variant A's servos with its own USB and voice scripts and the hall sensor there from
// the start.
// Variant H (RIG_VARIANT=H, make hold; src/main.c alone): the voice words and hold, on variant A's
// servos with the elbow from `hall fake` (script_h, voice_h).
// Variant E (RIG_VARIANT=E, make emg; src/main.c alone): the EMG clench as voice's open or close, by
// what the fingers do, on variant A's servos with the elbow from `hall fake` (script_e, rig_adc()).
// Variants Q, R, S (make quick; src/main.c alone): power-up from the encoder angles. Q from src/main.c's
// variant A settings (autostart 1: homeall at power-up, which keeps the open angles), then autostart 2
// and save; R from Q's, the fingers part-closed at power-up (40, 20, 60 deg); S as R with M3's
// encoder 1500 counts off (a tendon that slipped). In all three the gearbox holds a finger with torque
// off (the springs can't back-drive it, as on the hand). R's supply is 7.3 V: under the nominal 7.4 V.
static int phone_on(void) {
  static int on = -1;
  if (on < 0) on = getenv("RIG_PHONE") && atoi(getenv("RIG_PHONE"));
  return on;
}
static char variant(void) {
  static char v;
  if (!v) v = getenv("RIG_VARIANT") ? getenv("RIG_VARIANT")[0] : 'A';
  return v;
}
static int variant_b(void) { return variant() == 'B'; }
static int variant_c(void) { return variant() == 'C'; }
static int variant_h(void) { return variant() == 'H'; }
static int variant_e(void) { return variant() == 'E'; }
static int variant_quick(void) { return variant() == 'Q' || variant() == 'R' || variant() == 'S'; }
uint32_t rig_cycles(void) { return (uint32_t)(rig_us * (RIG_F_CPU / 1000000.0)); }

static void out(const char *kind, const char *text) { printf("%10.6f %s %s\n", rig_us * 1e-6, kind, text); }

// ---- Timer and lock ----------------------------------------------------------------
void (*rig_timer_fn)(void);
uint32_t rig_timer_period, rig_timer_next_period;
uint64_t rig_timer_next;
uint32_t rig_basepri;
int rig_in_isr;

void rig_timer_start(void (*fn)(void), uint32_t period_us) {
  rig_timer_fn = fn;
  rig_timer_period = rig_timer_next_period = period_us;
  rig_timer_next = rig_us + period_us;
}

void rig_timer_update(uint32_t period_us) { rig_timer_next_period = period_us; }

static void plant_step(double dt);
static void esp_report(void);

// A loop() pass takes 50 us; the control interrupt runs between passes when due (once, late, if
// a pass took longer than a period, as on the PIT).
void rig_run(void (*setup)(void), void (*loop)(void), double end_s) {
  uint64_t last_plant = 0;
  setup();
  while (rig_us < (uint64_t)(end_s * 1e6)) {
    loop();
    if (rig_basepri) {
      out("!", "lock still held after a loop() pass");
      rig_basepri = 0;
    }
    rig_us += 50;
    if (rig_timer_fn && rig_us >= rig_timer_next) {
      plant_step((rig_us - last_plant) * 1e-6);
      last_plant = rig_us;
      rig_in_isr = 1;
      rig_timer_fn();
      rig_in_isr = 0;
      rig_timer_period = rig_timer_next_period;
      while (rig_timer_next <= rig_us) rig_timer_next += rig_timer_period;
    } else if (!rig_timer_fn) {
      plant_step((rig_us - last_plant) * 1e-6);
      last_plant = rig_us;
    }
  }
  if (phone_on()) esp_report();
  char b[80];
  uint32_t crc = 0xFFFFFFFF;
  const uint8_t *e = rig_eeprom();
  for (int i = 0; i < 4284; ++i) {
    if (i >= 1024 && i < 1040) continue;  // the open angles' record: its own line below
    crc ^= e[i];
    for (int k = 0; k < 8; ++k) crc = crc >> 1 ^ (0xEDB88320 & -(crc & 1));
  }
  snprintf(b, sizeof b, "crc32 %08X, first bytes", ~crc);
  out("EEPROM", b);
  const char *path = getenv("RIG_EEPROM_OUT");
  FILE *f = path ? fopen(path, "wb") : NULL;
  if (f) fwrite(e, 1, 4284, f), fclose(f);
  for (int i = 0; i < 760; i += 38) {
    char h[80];
    for (int k = 0; k < 38; ++k) sprintf(h + 2 * k, "%02X", e[i + k]);
    out("EEPROM", h);
  }
  char h[48] = "@1024 ";
  for (int k = 0; k < 16; ++k) sprintf(h + 6 + 2 * k, "%02X", e[1024 + k]);
  out("EEPROM", h);
}

void rig_bus_check(void) {
  if (rig_timer_fn && !rig_in_isr && !rig_basepri) out("!", "servo bus used from loop() outside the lock");
}

// ---- Servos ------------------------------------------------------------------------
// Closing angle th (rad), motor model as lib/handctl's defaults, opening springs, a viscous
// gearbox, the mechanical stops, and for M2 an object at 60 deg. M1 starts in PWM mode, M2 with an
// EEPROM setting to fix, M3 with response level 0 (never acknowledges writes); M3 is unplugged
// between 33 and 36 s.
#define RAD_PER_COUNT (2 * M_PI / 4096)
typedef struct {
  uint8_t r[256];
  double th, w;
  double stop, counts0;
  int dir;  // counts per closing
} Sim;
static Sim sim[3];
static int sim_ready;

static void put16(uint8_t *p, int v) { p[0] = v & 0xFF, p[1] = (v >> 8) & 0xFF; }
static int sm16(int v) { return v < 0 ? (-v & 0x7FFF) | 0x8000 : v & 0x7FFF; }
static int get_sm(const uint8_t *p, int sign_bit) {
  const int v = p[0] | p[1] << 8;
  return v & sign_bit ? -(v & (sign_bit - 1)) : v & (sign_bit - 1);
}

static void sim_init(void) {
  if (sim_ready) return;
  sim_ready = 1;
  const double stops[3] = {100, 110, 95};
  const int dirs[3] = {1, 1, -1};
  for (int i = 0; i < 3; ++i) {
    Sim *s = &sim[i];
    s->stop = stops[i] * M_PI / 180;
    s->dir = variant_b() && i == 1 ? -dirs[i] : dirs[i];
    s->counts0 = 1000 + 1000 * i + (variant() == 'S' && i == 2 ? 1500 : 0);  // S: M3's tendon slipped
    s->r[8] = i == 2 ? 0 : 1;  // response level
    s->r[18] = 0x1C;           // phase
    s->r[19] = 0x2C;           // unload conditions
    put16(s->r + 28, 230);     // protection current
    s->r[30] = 1;              // resolution
    s->r[38] = i == (variant_b() ? 2 : 1) ? 20 : 10;  // protection time: M2's (B: M3's) is wrong
    s->r[55] = 1;
    s->r[33] = i == 0 ? 2 : 0;  // M1 left in PWM mode...
    s->r[40] = i == 0 ? 1 : 0;
    put16(s->r + 44, i == 0 ? 300 : 0);  // ...still driving
    put16(s->r + 48, 500);
    static const double part_closed[3] = {40, 20, 60};  // R, S: deg at power-up
    s->th = variant() == 'R' || variant() == 'S' ? part_closed[i] * M_PI / 180 : 0.02 * i;
  }
}

static Sim *sim_of(uint8_t id) { return id >= 1 && id <= 3 ? &sim[id - 1] : NULL; }

bool rig_servo_present(uint8_t id) {
  sim_init();
  if (variant_b()) return sim_of(id) && !(id == 3 && rig_us < 3000000);
  return sim_of(id) && !(variant() == 'A' && id == 3 && rig_us >= 33000000 && rig_us < 36000000);
}

bool rig_servo_deaf(uint8_t id) { return variant_c() && id == 1 && rig_us >= 16000000 && rig_us < 18000000; }
bool rig_servo_acks(uint8_t id) { return rig_servo_present(id) && sim_of(id)->r[8] != 0 && !rig_servo_deaf(id); }

static void refresh(Sim *s) {
  const int counts = (int)lround(s->counts0 + s->dir * s->th / RAD_PER_COUNT);
  put16(s->r + 56, sm16(counts));
  put16(s->r + 58, sm16((int)lround(s->dir * s->w / RAD_PER_COUNT)));
  s->r[62] = rig_us < (variant_b() ? 2000000 : 200000) ? 50 : variant() == 'R' ? 73 : 121;  // the supply comes up later; R: low
  s->r[63] = 31;
  s->r[65] = 0;
  if (variant() == 'A' && s == &sim[0] && rig_us >= 40000000 && rig_us < 40300000) {  // M1 trips on overload
    s->r[40] = 0;
    s->r[65] = 0x20;
  }
  if (variant_c() && s == &sim[2] && rig_us < 2500000) s->r[38] = 20;  // M3's setting doesn't stick
  if (variant_c() && s == &sim[0] && rig_us >= 9500000 && rig_us < 9800000) s->r[40] = 0;  // M1 lost power
  const double duty = s->r[33] == 2 && s->r[40] ? get_sm(s->r + 44, 0x400) / 1000.0 : 0;
  const double i = (12 * fabs(duty) - 1.25 * fabs(s->w)) / 1.87;
  put16(s->r + 69, (int)lround(fabs(duty) * fabs(i) / 0.0065) & 0x7FFF);
}

int rig_servo_read(uint8_t id, uint8_t reg, uint8_t *data, int n) {
  rig_bus_check();
  if (!rig_servo_present(id)) {
    rig_us += RIG_TIMEOUT_US;
    return 0;
  }
  Sim *s = sim_of(id);
  refresh(s);
  memcpy(data, s->r + reg, n);
  return n;
}

int rig_servo_write(uint8_t id, uint8_t reg, const uint8_t *data, int n, bool ack) {
  rig_bus_check();
  if (rig_servo_present(id)) memcpy(sim_of(id)->r + reg, data, n);
  if (!ack) return 1;
  if (rig_servo_acks(id)) return 1;
  rig_us += RIG_TIMEOUT_US;
  return 0;
}

// One packet (or several) as sent on the wire; the status packets that come back.
void rig_servo_packet(const uint8_t *p, int n, uint8_t *reply, int *reply_n) {
  sim_init();
  *reply_n = 0;
  for (int at = 0; at + 6 <= n;) {
    if (p[at] != 0xFF || p[at + 1] != 0xFF) {
      ++at;
      continue;
    }
    const uint8_t id = p[at + 2], len = p[at + 3], ins = p[at + 4];
    const uint8_t *q = p + at + 5;
    uint8_t sum = 0;
    for (int i = 2; i < len + 3; ++i) sum += p[at + i];
    if ((uint8_t)~sum != p[at + len + 3]) out("!", "bad checksum on the servo bus");
    at += len + 4;
    if (ins == 0x83) {  // SYNC_WRITE
      const int each = q[1];
      for (int k = 2; k + each + 1 <= len - 2; k += each + 1) {
        if (rig_servo_present(q[k])) memcpy(sim_of(q[k])->r + q[0], q + k + 1, each);
      }
      continue;
    }
    if (!rig_servo_present(id)) continue;
    Sim *s = sim_of(id);
    uint8_t *r = reply + *reply_n;
    int m = 0;
    if (ins == 0x02) {  // READ
      refresh(s);
      m = q[1];
      memcpy(r + 5, s->r + q[0], m);
    } else if (ins == 0x03) {  // WRITE
      memcpy(s->r + q[0], q + 1, len - 3);
      if (!rig_servo_acks(id)) continue;
    } else {
      continue;
    }
    r[0] = r[1] = 0xFF;
    r[2] = id;
    r[3] = m + 2;
    r[4] = 0;
    sum = 0;
    for (int i = 2; i < m + 5; ++i) sum += r[i];
    r[m + 5] = ~sum;
    *reply_n += m + 6;
  }
}

static void plant_step(double dt) {
  sim_init();
  const double h = 1e-4;
  for (int i = 0; i < 3; ++i) {
    Sim *s = &sim[i];
    for (double t = 0; t < dt; t += h) {
      const bool on = s->r[40] != 0;
      if (on && s->r[33] == 0) {  // position mode: to the goal at 800 counts/s
        const double goal = (get_sm(s->r + 42, 0x8000) - s->counts0) * s->dir * RAD_PER_COUNT;
        const double step = 800 * RAD_PER_COUNT * h;
        s->w = 0;
        s->th += fmax(-step, fmin(step, goal - s->th));
      } else {
        // Closing duty (positive duty lowers the counts: duty_sign -1), motor, springs, object.
        if (!on && variant_quick()) {  // the gearbox holds it
          s->w = 0;
          continue;
        }
        const double duty = on && s->r[33] == 2 ? -s->dir * get_sm(s->r + 44, 0x400) / 1000.0 : 0;
        const double motor = on && s->r[33] == 2 ? 0.94 * (12 * duty - 1.25 * s->w) / 1.87 : 0;
        double load = 0.1 + 0.3 * s->th;
        if (i == 1 && s->th > 60 * M_PI / 180) load += 4 * (s->th - 60 * M_PI / 180);
        double net = motor - load - 0.05 * s->w;
        if (fabs(s->w) < 1e-3 && fabs(net) < 0.03) net = 0, s->w = 0;  // static friction
        s->w += net / 0.012 * h;
        s->th += s->w * h;
      }
      if (s->th < 0) s->th = 0, s->w = fmax(s->w, 0);
      if (s->th > s->stop) s->th = s->stop, s->w = fmin(s->w, 0);
    }
  }
}

// ---- I2C: the display on bus 4, the TMAG5273 on bus 1 (from 82.5 s) ------------------
static uint8_t frame[4000];
static uint64_t chunks;
static uint8_t tmag_reg, tmag_cfg[4];
static int frames;

static double elbow(double t) {  // 0 straight .. 1 bent
  if (variant_b()) return t < 10 ? 0 : t < 12 ? (t - 10) / 2 : 1;
  if (t < 85.0) return 0;
  if (t < 85.5) return (t - 85.0) / 0.5;
  if (t < 86.0) return 1;
  if (t < 86.5) return 1 - (t - 86.0) / 0.5;
  if (t < 87.0) return 0;
  if (t < 95.0) return 0.5 - 0.5 * cos(2 * M_PI * (t - 87.0) / 4);
  return 0;
}

static bool tmag_there(void) { return phone_on() || (variant_b() ? rig_us < 15000000 : rig_us >= 82500000); }

static int tmag_byte(uint8_t reg) {
  const int x = (int)lround((10 + 60 * elbow(rig_us * 1e-6)) / (80.0 / 32768));
  switch (reg) {
    case 0x00: case 0x01: case 0x02: case 0x03: return tmag_cfg[reg];
    case 0x0D: return 1;
    case 0x0E: return 0x49;
    case 0x0F: return 0x54;
    case 0x12: return x >> 8 & 0xFF;
    case 0x13: return x & 0xFF;
    case 0x16: return 0;
    case 0x17: return 3;  // a little Z
    default: return 0;
  }
}

static int phone_packet(const uint8_t *p, int n);
static int phone_mailbox(uint8_t *m, int n);

// The display's ESP32 (../pantalla) needs its writes (e-ink and phone link) at least 2 ms apart (its
// I2C task, a 128-byte buffer) and reloads its mailbox after each: a read wants 1 ms after a write.
// Here transfers take no time: the gaps are from start to start. Each pass is 50 us.
static uint64_t esp_write_us;
static int esp_writes;
static double esp_write_gap = 1e9, esp_read_gap = 1e9;  // the shortest seen, ms

int rig_i2c_write(int bus, uint8_t addr, const uint8_t *data, int n, bool stop) {
  (void)stop;
  if (bus == 4 && addr == 0x42) {
    const double gap = (rig_us - esp_write_us) * 1e-3;
    if (esp_writes++ && gap < esp_write_gap) esp_write_gap = gap;
    if (esp_writes > 1 && gap < 2) out("!", "writes to the display's ESP32 less than 2 ms apart");
    esp_write_us = rig_us;
  }
  if (bus == 4 && addr == 0x42 && phone_on() && n > 0 && data[0] && strchr("TVFHGMK", data[0]))
    return phone_packet(data, n);
  if (bus == 1) {
    if (addr != 0x35 || !tmag_there()) return 2;
    if (n > 0) tmag_reg = data[0];
    for (int i = 1; i < n; ++i, ++tmag_reg) {
      if (tmag_reg < 4) tmag_cfg[tmag_reg] = data[i];
    }
    return 0;
  }
  if (addr != 0x42 || n < 4 || (variant_b() && rig_us < 6000000)) return 2;
  if (data[0] == 'C' && n == 84 && data[2] < 50) {
    memcpy(frame + data[2] * 80, data + 3, 80);
    chunks |= 1ull << data[2];
  } else if (data[0] == 'S') {
    char b[120];
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < 4000; ++i) {
      crc ^= frame[i];
      for (int k = 0; k < 8; ++k) crc = crc >> 1 ^ (0xEDB88320 & -(crc & 1));
    }
    snprintf(b, sizeof b, "%d: frame %u, flags %u, chunks %s, crc32 %08X", frames, data[1], data[2],
             chunks == (1ull << 50) - 1 ? "all" : "MISSING", ~crc);
    out("FRAME", b);
    const char *dir = getenv("RIG_FRAMES");  // dump the frames as PBM there
    if (dir) {
      char path[300];
      snprintf(path, sizeof path, "%s/frame_%03d.pbm", dir, frames);
      FILE *f = fopen(path, "wb");
      if (f) {
        fprintf(f, "P4\n128 250\n");
        fwrite(frame, 1, 4000, f);
        fclose(f);
      }
    }
    ++frames;
    chunks = 0;
  }
  return 0;
}

static void esp_report(void) {
  char b[120];
  snprintf(b, sizeof b, "I2C 0x42: %d writes, at least %.2f ms apart; mailbox reads at least %.2f ms after a write",
           esp_writes, esp_write_gap, esp_read_gap);
  out("PHONE", b);
}

int rig_i2c_read(int bus, uint8_t addr, uint8_t *data, int n) {
  if (bus == 4 && addr == 0x42 && esp_writes) {
    const double gap = (rig_us - esp_write_us) * 1e-3;
    if (gap < esp_read_gap) esp_read_gap = gap;
    if (gap < 1) out("!", "a mailbox read less than 1 ms after a write to the display's ESP32");
  }
  if (bus == 4 && addr == 0x42 && phone_on()) return phone_mailbox(data, n);
  if (bus != 1 || addr != 0x35 || !tmag_there()) return 0;
  for (int i = 0; i < n; ++i) data[i] = tmag_byte(tmag_reg++);
  return n;
}

// ---- USB ---------------------------------------------------------------------------
typedef struct {
  double t;
  const char *line;
} Cmd;
static const Cmd script[] = {
    {1.0, "status"}, {1.0, "info"}, {1.0, "get k"}, {1.0, "get nope"}, {1.0, "set k 0.9"}, {1.0, "set k 99"},
    {1.0, "set grip_imp 0.5"}, {1.0, "set duty_sign 0"}, {1.0, "set nope 1"}, {1.0, "bogus"}, {1.0, "Help"},
    {1.0, "get"}, {1.0, "load"}, {1.5, "enable"}, {2.0, "dir 1 1"}, {2.0, "dir 2 1"}, {2.0, "dir 3 -1"}, {2.0, "dir 4 1"},
    {2.0, "dir all 1"}, {2.0, "dir 1 2"}, {2.2, "enable"}, {2.3, "enable 4"}, {2.5, "home"},
    {6.0, "max 1 90"}, {6.0, "max 2 here"}, {6.0, "max 2 85"}, {6.0, "max 3 80"}, {6.0, "max 1 abc"},
    {6.0, "max all 3"}, {6.1, "set duty_sign -1"}, {6.1, "defaults"}, {6.1, "load"}, {6.5, "move 1 30"}, {6.5, "move 2 45"}, {6.5, "torque 3 0.15"}, {6.5, "move all 3"},
    {9.0, "status"}, {9.0, "log 25"}, {9.5, "log 0"}, {9.6, "log 2.5"}, {10.0, "grab"}, {13.0, "grip 0.4"},
    {13.0, "grip 2"}, {14.0, "release"}, {17.0, "pose point 20 30 -"}, {17.0, "pose point 10 abc 3"},
    {17.0, "poses"}, {17.0, "pose point"}, {19.0, "pose rest here"}, {19.0, "pose rest"}, {19.5, "stop 1"},
    {19.5, "hold"}, {24.0, "voice off"}, {25.0, "voice on"}, {27.0, "word open"}, {27.0, "word banana"},
    {27.5, "open 2"}, {28.0, "set cal_speed 60"}, {28.0, "cal"}, {28.1, "cal 2 together"},
    {30.1, "info"}, {30.2, "status"}, {41.0, "enable 1"}, {41.5, "dir 1 1"},
    {46.0, "table"}, {46.0, "table 1"}, {46.0, "free"}, {46.1, "save"}, {46.1, "load"}, {46.1, "defaults"},
    {46.1, "status"}, {46.2, "load"}, {46.3, "set tension -0.15"}, {46.3, "set autostart 1"}, {46.4, "enable"},
    {46.5, "save"}, {46.6, "homeall"}, {47.0, "homeall"}, {50.0, "word close"}, {72.0, "homeall 2 fresh"},
    {77.0, "homeall 1"}, {78.0, "stop"}, {78.5, "open"}, {79.0, "emg on"}, {79.0, "emg"},
    // The open: the clenches find an open hand, which both toggles close (src/main.c's goes by the
    // fingers since 2026-11-30, the original's by the last command; held part way, they differ).
    // The EMG lines (the original has no such settings): low enough that src/main.c's detector
    // fires on the same sample as the original's on rig_adc()'s clenches.
    {80.0, "set emg_relax 1808"}, {80.0, "set emg_clench 1815"}, {80.0, "emg"}, {82.0, "hall on"}, {84.5, "hall open"},
    {85.8, "hall closed"}, {86.2, "hall"}, {90.0, "hall"}, {95.5, "pose point"}, {96.0, "park"}, {97.0, "free 3"},
    {97.0, "home 4"}, {98.0, "info"},
    {99.0, "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
           "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"},
    {99.2, "  \t "}, {99.5, "status"}, {99.6, "info"}, {99.65, "enable 1"}, {99.7, "wdtest"}, {100.0, "save"},
    {100.1, "set rate 250"}, {100.5, "status"}, {101.0, "free"}, {101.0, "hall off"}, {101.5, "save"},
    {101.6, "info"},
};
static const Cmd script_b[] = {
    {0.5, "status"}, {0.6, "word close"}, {0.6, "word open"}, {0.6, "pose rest"},
    {1.5, "hold"}, {1.6, "homeall"}, {2.5, "set autostart 0"}, {4.0, "homeall 1"}, {4.0, "homeall 3"},
    {4.0, "homeall 2"}, {10.0, "hall on"}, {11.0, "hall"}, {20.0, "status"}, {30.0, "enable"}, {30.1, "home 1"},
    {31.0, "pose point"}, {32.0, "park"}, {38.0, "status"}, {38.5, "info"},
};
static const Cmd script_c[] = {
    {0.5, "status"}, {9.0, "status"}, {10.0, "status"}, {16.2, "free 1"}, {16.5, "enable 1"}, {17.0, "status"},
    {18.5, "status"}, {19.0, "home 1"}, {19.9, "set runaway_speed 150"}, {20.0, "torque 1 1.2"}, {21.0, "status"},
    {21.1, "set runaway_speed 30"}, {21.2, "enable 1"}, {21.3, "park 1"}, {22.0, "status"}, {22.1, "homeall 1"},
    {30.0, "status"}, {30.1, "set runaway_speed 200"}, {30.2, "free 1"}, {31.0, "status"},
};
// RIG_PHONE=1: the PC sets the hand up, the rest comes from the phone (phone_script).
static const Cmd script_phone[] = {
    {0.5, "dir 1 1"}, {0.5, "dir 2 1"}, {0.5, "dir 3 -1"}, {0.5, "zero"}, {0.5, "max 1 90"}, {0.5, "max 2 85"},
    {0.5, "max 3 80"}, {0.5, "hall on"},
};
// Variant H: the elbow (hall fake) drives the hand, then hold, stop, point and the words without an
// action; hold.awk checks what the hand did. The voice's part is voice_h.
static const Cmd script_h[] = {
    {0.5, "dir 1 1"}, {0.5, "dir 2 1"}, {0.5, "dir 3 -1"}, {0.5, "enable"}, {0.5, "zero"}, {0.5, "max 1 90"},
    {0.5, "max 2 85"}, {0.5, "max 3 80"}, {0.5, "hall fake 0"}, {0.5, "hall on"},
    {1.0, "hall fake 50"},   // half bent: the fingers close toward half (voice hold at 1.3: they stop)
    {1.6, "hall fake 100"},  // the arm bends on, the hand stays
    {2.5, "hall"}, {3.0, "hall fake 0"},  // straight: the hand still stays
    {3.5, "word hold"},      // a second hold changes nothing
    {4.0, "word open"},      // ends it; the elbow takes the hand again straight
    {6.0, "hall fake 90"},   // M2 meets the object at 60 deg and grips (voice stop at 8.0)
    {8.3, "hall fake 0"}, {9.0, "hall fake 100"}, {9.5, "hall"},
    {10.0, "word close"},    // ends it; the elbow, fully bent, takes the hand once it has stopped
    {13.0, "word open"}, {13.0, "hall fake 0"},  // (voice close at 15.2)
    {16.0, "word hold"},     // the voice's grab still closing: it stops there
    {16.1, "hall fake 100"}, {17.0, "hall fake 50"},
    {17.5, "word point"},    // M1 and M3 to their closed limits, M2 stays
    {19.5, "word one"}, {19.5, "word release"}, {19.5, "word rest"}, {19.5, "word zero"},
    {19.6, "stop"}, {19.7, "hall fake 100"}, {20.5, "hall"},
};
// Variant E: clenches (rig_adc()) at 4.5, 12.5, 14.5, 17 and 19 s; emg.awk checks what each did.
static const Cmd script_e[] = {
    {0.5, "dir 1 1"}, {0.5, "dir 2 1"}, {0.5, "dir 3 -1"}, {0.5, "enable"}, {0.5, "zero"}, {0.5, "max 1 90"},
    {0.5, "max 2 85"}, {0.5, "max 3 80"}, {0.5, "set emg_relax 1900"}, {0.5, "set emg_clench 2200"},
    {0.5, "emg on"}, {0.5, "hall fake 0"}, {0.5, "hall on"},
    {1.0, "hall fake 100"},  // the elbow closes the hand, M2 grips the object at 60 deg (clench at 4.5: open)
    {6.5, "hall fake 0"},    // straight: the elbow takes the hand again
    {7.0, "word close"},     // the elbow keeps out until the arm is fully bent
    {10.0, "hall fake 100"}, {10.5, "hall fake 0"},  // it takes the hand, and opens it (clench at 12.5: close)
    {18.0, "word hold"},     // the clench's close (17.0) stops part way (clench at 19: open)
};
// Variants Q, R, S (power-up from the encoder angles): Q waits out the homeall at power-up, then makes
// quick start the power-up and saves; R and S only look.
static const Cmd script_q[] = {
    {30.0, "free"}, {30.1, "set autostart 2"}, {30.2, "save"}, {30.3, "info"},
};
static const Cmd script_r[] = {
    {0.5, "info"}, {6.0, "info"},
};
static const Cmd *cmds(size_t *n) {
  if (variant() == 'Q') {
    *n = sizeof script_q / sizeof script_q[0];
    return script_q;
  }
  if (variant_quick()) {
    *n = sizeof script_r / sizeof script_r[0];
    return script_r;
  }
  if (variant_h()) {
    *n = sizeof script_h / sizeof script_h[0];
    return script_h;
  }
  if (variant_e()) {
    *n = sizeof script_e / sizeof script_e[0];
    return script_e;
  }
  if (phone_on()) {
    *n = sizeof script_phone / sizeof script_phone[0];
    return script_phone;
  }
  if (variant_c()) {
    *n = sizeof script_c / sizeof script_c[0];
    return script_c;
  }
  *n = variant_b() ? sizeof script_b / sizeof script_b[0] : sizeof script / sizeof script[0];
  return variant_b() ? script_b : script;
}
static size_t script_at, char_at;
static char out_line[1024];
static int out_n;

bool rig_usb_connected(void) {
  const double t = rig_us * 1e-6;
  return t >= 0.3 && !(t >= 98.3 && t < 98.6);
}

int rig_usb_room(void) {
  const double t = rig_us * 1e-6;
  return !variant_c() && t >= 30.0 && t < 30.5 ? 120 : 1 << 20;  // a host that isn't reading: long lines are dropped
}

int rig_usb_available(void) {
  size_t n;
  const Cmd *c = cmds(&n);
  if (script_at >= n || rig_us < c[script_at].t * 1e6) return 0;
  return (int)(strlen(c[script_at].line) + 1 - char_at);
}

int rig_usb_read(void) {
  if (!rig_usb_available()) return -1;
  size_t n;
  const char *l = cmds(&n)[script_at].line;
  const int c = l[char_at] ? l[char_at++] : '\n';
  if (c == '\n') ++script_at, char_at = 0;
  return c;
}

void rig_usb_write(const void *data, int n) {
  for (int i = 0; i < n; ++i) {
    const char c = ((const char *)data)[i];
    if (c == '\n' || out_n == (int)sizeof out_line - 1) {
      out_line[out_n] = 0;
      out("USB", out_line);
      out_n = 0;
    } else {
      out_line[out_n++] = c;
    }
  }
}

// ---- EEPROM, EMG, LED, audio, voice ----------------------------------------------------
uint8_t *rig_eeprom(void) {
  static uint8_t e[4284];
  static int erased;
  if (!erased) {
    erased = 1;
    memset(e, 0xFF, sizeof e);
    const char *path = getenv("RIG_EEPROM_IN");
    FILE *f = path ? fopen(path, "rb") : NULL;
    if (f) {
      if (fread(e, 1, sizeof e, f) != sizeof e) out("!", "short EEPROM file");
      fclose(f);
    }
  }
  return e;
}

// The EMG module rests near 1800 counts and rises ~800 with a clench: at 81.5 s (short: the
// original's offset tracking then lets it see the next one from its first sample too) and 83 s, and
// in the phone session at 6.3 s, after its "emg on"; variant E's (script_e) for 0.15 s each.
int rig_adc(void) {
  static const double clenches_e[] = {4.5, 12.5, 14.5, 17.0, 19.0};
  const double t = rig_us * 1e-6;
  bool clench = phone_on() ? t >= 6.3 && t < 6.45 : (t >= 81.5 && t < 81.7) || (t >= 83.0 && t < 83.6);
  if (variant_e()) {
    clench = false;
    for (size_t i = 0; i < sizeof clenches_e / sizeof clenches_e[0]; ++i) clench |= t >= clenches_e[i] && t < clenches_e[i] + 0.15;
  }
  return (int)lround(1800 + 15 * sin(2 * M_PI * 37 * t) + (clench ? 800 : 0));
}

void rig_led(int on) {
  static int led = -1;
  if (on == led) return;
  led = on;
  out("LED", on ? "on" : "off");
}

int rig_audio_due(uint64_t taken) {
  const uint64_t arrived = rig_us * 48000 / 1000000 / 128;
  return arrived > taken ? (int)(arrived - taken) : 0;
}

// Events: 0 none, 1 wake, 2 command, 3 ignored, 4 timeout (KWS_EV_*). Words: kws_labels.h.
static const rig_voice_t voice[] = {
    {20.0, 1, 12, 19},  // computer
    {20.6, 2, 14, 0},   // close
    {22.0, 3, 13, 0},   // open, without the wake word
    {23.0, 2, 19, 0},   // stop
    {23.2, 1, 12, 19},  // computer
    {23.5, 4, -1, 0},   // timeout
    {24.5, 2, 13, 0},   // open, voice off
    {26.9, 2, 1, 0},    // unknown: does nothing
    {77.5, 2, 19, 0},   // stop, while homeall runs
};
static const rig_voice_t voice_b[] = {
    {12.5, 2, 19, 0},  // stop, while homeall runs
};
static const rig_voice_t voice_h[] = {
    {1.3, 2, 15, 0},    // hold, without the wake word: the hand stops where it is
    {8.0, 2, 19, 0},    // stop, without the wake word
    {15.0, 1, 12, 19},  // computer
    {15.2, 2, 14, 0},   // close
};
static const rig_voice_t voice_phone[] = {
    {5.7, 1, 12, 19},  // computer
    {5.9, 2, 14, 0},   // close
};
static size_t voice_at;

const rig_voice_t *rig_voice_due(void) {
  if (variant_c() || variant_quick() || variant_e()) return NULL;
  const rig_voice_t *v = variant_h() ? voice_h : phone_on() ? voice_phone : variant_b() ? voice_b : voice;
  const size_t n = variant_h()   ? sizeof voice_h / sizeof voice_h[0]
                   : phone_on()  ? sizeof voice_phone / sizeof voice_phone[0]
                   : variant_b() ? sizeof voice_b / sizeof voice_b[0]
                                 : sizeof voice / sizeof voice[0];
  if (voice_at >= n || rig_us < v[voice_at].t * 1e6) return NULL;
  return &v[voice_at++];
}

// ---- The phone link (RIG_PHONE=1): the display's ESP32 with a phone on Bluetooth ------------
// The phone connects at PHONE_ON (telemetry every 100 ms, every stream) and sends phone_script's
// lines, which the ESP32 serves in mailbox chunks (hand_link.h) until the Teensy's 'K' takes each;
// the phone goes at PHONE_OFF. Quirks: after the 'K' of "status" the ESP32 serves that chunk again
// (an old seq: to acknowledge, never to run twice); "info" comes from an ESP32 that started again,
// its seq back at 1, the seq "status" had (it is new: mailboxes without a command came between); the
// 'K' of the pose line's second chunk is lost (the chunk stays in the mailbox: it must not be added
// twice); the first read of "word open" comes garbled (bad crc). Every packet the Teensy writes is checked and decoded into a PHONE line, and so
// is what the ESP32 serves (R lines). RIG_PHONE_DUMP=<path> also writes them to a file (below).
#define PHONE_ON 1.0
#define PHONE_OFF 6.5
typedef struct {
  double t;
  const char *line;
  int quirk;  // 1 served again after its 'K'; 2 the 'K' of its second chunk lost; 3 its first read garbled;
              // 4 its seq starts again at 1
} PhoneCmd;
static const PhoneCmd phone_script[] = {
    {1.5, "status", 1},
    {2.0, "info", 4},
    {2.5, "enable", 0},
    {3.0, "move 1 30", 0},
    {4.0, "pose rest 10.50000000000000 20.2500000000000 30.1250000000000", 2},
    {4.5, "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
          "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx", 0},  // 170 characters: too long
    {5.0, "word open", 3},
    // The EMG as the app tunes it on the graph (the level shows from the first 'G'): the lines (the
    // threshold in 'T' and 'G' is 0 until the clench line), then on; the clench at 6.3 s opens the
    // hand (the voice closed it).
    {5.5, "set emg_relax 1900", 0},
    {5.75, "set emg_clench 2200", 0},
    {6.0, "emg on", 0},
};
static size_t ph_at;         // the script line being served
static size_t ph_sent;       // its bytes the Teensy took
static uint8_t ph_seq, ph_last;  // the chunk's seq in the mailbox (0: none), the last seq given
static int ph_quirk, ph_chunks;  // the quirk done; chunks of this line taken
static int ph_was_on;
static char ph_text[400];  // 'M' text until its '\n'
static int ph_text_n;

static int phone_connected(void) { return rig_us >= PHONE_ON * 1e6 && rig_us < PHONE_OFF * 1e6; }

// A chunk is waiting: the script line, from where the Teensy took it to.
static const char *phone_chunk(size_t *k, int *more) {
  if (ph_at >= sizeof phone_script / sizeof phone_script[0] || rig_us < phone_script[ph_at].t * 1e6) return NULL;
  const char *l = phone_script[ph_at].line;
  const size_t len = strlen(l);
  *k = len - ph_sent < HL_CMD_CHUNK ? len - ph_sent : HL_CMD_CHUNK;
  *more = ph_sent + *k < len;
  return l;
}

// RIG_PHONE_DUMP=<path>: every packet the Teensy writes to the ESP32, every mailbox the ESP32
// serves (when it changes) and what the phone does, one JSON object a line: "type" (the packet's;
// 'C' the phone came or went, 'W' it wrote a command line), "t" (s), "hex" (the bytes, crc
// included), then the values decoded here under hand_link.h's names in its units (HL_T_EMG_THR:
// "emg_thr", 0.01 mT as an integer). The fixture of the app's, the bridge's and the ESP32's tests
// (make fixture).
typedef struct {
  const char *name;
  int at, kind;  // offset; kind 1 u8, -1 i8, 2 u16, -2 i16, 4 u32
} DumpField;
static const DumpField T_FIELDS[] = {
    {"ms", HL_T_MS, 4},           {"action", HL_T_ACTION, 1},   {"elbow", HL_T_ELBOW, 1},  {"inputs", HL_T_INPUTS, 1},
    {"closure", HL_T_CLOSURE, 1}, {"field", HL_T_FIELD, 2},     {"battery", HL_T_BATTERY, 1}, {"load", HL_T_LOAD, 1},
    {"emg", HL_T_EMG, 2},         {"emg_thr", HL_T_EMG_THR, 2}, {"grip", HL_T_GRIP, 2},    {"grip_max", HL_T_GRIP_MAX, 2},
    {"heard", HL_T_HEARD, 1},     {"heard_n", HL_T_HEARD_N, 1}, {NULL, 0, 0}};
static const DumpField S_FIELDS[] = {
    {"id", HL_S_ID, 1},         {"link", HL_S_LINK, 1},     {"mode", HL_S_MODE, -1},     {"flags", HL_S_FLAGS, 1},
    {"deg", HL_S_DEG, -2},      {"ref", HL_S_REF, -2},      {"limit", HL_S_LIMIT, -2},   {"ma", HL_S_MA, -2},
    {"ref_ma", HL_S_REF_MA, -2}, {"duty", HL_S_DUTY, -2},   {"torque", HL_S_TORQUE, -2}, {"object", HL_S_OBJECT, -2},
    {"grip", HL_S_GRIP, -2},    {"volts", HL_S_VOLTS, 1},   {"temp", HL_S_TEMP, 1},      {"alarm", HL_S_ALARM, 1},
    {NULL, 0, 0}};
static const DumpField V_FIELDS[] = {{"run", HL_V_RUN, 1},     {"awake", HL_V_AWAKE, 1}, {"level", HL_V_LEVEL, -1},
                                     {"peak", HL_V_PEAK, -1},  {"noise", HL_V_NOISE, -1}, {"threshold", HL_V_THRESHOLD, 1},
                                     {NULL, 0, 0}};
static const DumpField G_FIELDS[] = {{"n", 0, 1}, {"env", 1, 2}, {"threshold", 3, 2}, {NULL, 0, 0}};
static const DumpField R_FIELDS[] = {{"flags", HL_R_FLAGS, 1},     {"seq", HL_R_SEQ, 1}, {"period", HL_R_PERIOD, 1},
                                     {"streams", HL_R_STREAMS, 1}, {"len", HL_R_LEN, 1}, {NULL, 0, 0}};

static FILE *dump_file(void) {
  static FILE *f;
  static int opened;
  if (!opened) {
    opened = 1;
    if (getenv("RIG_PHONE_DUMP")) f = fopen(getenv("RIG_PHONE_DUMP"), "w");
  }
  return f;
}

static long dump_value(const uint8_t *p, int kind) {
  switch (kind) {
    case -1: return (int8_t)p[0];
    case 2: return hl_get16(p);
    case -2: return (int16_t)hl_get16(p);
    case 4: return hl_get16(p) | (long)hl_get16(p + 2) << 16;
  }
  return p[0];
}

// ,"name":value for each field (no comma before the first when first is set: an object's start)
static void dump_fields(FILE *f, const uint8_t *p, const DumpField *fs, int first) {
  for (; fs->name; ++fs, first = 0) fprintf(f, "%s\"%s\":%ld", first ? "" : ",", fs->name, dump_value(p + fs->at, fs->kind));
}

static void dump_array(FILE *f, const char *name, const uint8_t *p, int count, int kind) {
  fprintf(f, ",\"%s\":[", name);
  for (int i = 0; i < count; ++i) fprintf(f, "%s%ld", i ? "," : "", dump_value(p + i * abs(kind), kind));
  fputc(']', f);
}

// A JSON string.
static void dump_str(FILE *f, const char *s, size_t n) {
  fputc('"', f);
  for (size_t i = 0; i < n; ++i) {
    const unsigned char c = s[i];
    if (c == '"' || c == '\\') fprintf(f, "\\%c", c);
    else if (c == '\n') fputs("\\n", f);
    else if (c < 32 || c > 126) fprintf(f, "\\u%04x", c);
    else fputc(c, f);
  }
  fputc('"', f);
}

static void dump_start(FILE *f, char type, const uint8_t *p, int n) {
  fprintf(f, "{\"type\":\"%c\",\"t\":%.6f", type, rig_us * 1e-6);
  if (!n) return;
  fputs(",\"hex\":\"", f);
  for (int i = 0; i < n; ++i) fprintf(f, "%02x", p[i]);
  fputc('"', f);
}

// A packet from the Teensy (esp: what the ESP32 did with a 'K': "took", "stale", "lost") or a mailbox.
static void dump_packet(const uint8_t *p, int n, const char *esp) {
  FILE *f = dump_file();
  if (!f) return;
  const uint8_t *d = p + 1;
  dump_start(f, (char)p[0], p, n);
  switch (p[0]) {
    case 'T':
      fprintf(f, ",\"version\":%u", p[1]);
      dump_fields(f, p + 2, T_FIELDS, 0);
      fputs(",\"servos\":[", f);
      for (int i = 0; i < HL_SERVOS; ++i) {
        fputs(i ? ",{" : "{", f);
        dump_fields(f, p + 2 + HL_T_SERVOS + i * HL_SERVO_BYTES, S_FIELDS, 1);
        fputc('}', f);
      }
      fputc(']', f);
      break;
    case 'V':
      dump_fields(f, d, V_FIELDS, 0);
      dump_array(f, "probs", d + HL_V_PROBS, HL_VOICE_CLASSES, 1);
      break;
    case 'F':
      fprintf(f, ",\"n\":%u", d[0]);
      dump_array(f, "bands", d + 1, HL_F_FRAMES * HL_F_BANDS, 1);
      break;
    case 'H':
      fprintf(f, ",\"n\":%u", d[0]);
      dump_array(f, "xyz", d + 1, HL_H_SAMPLES * 3, -2);
      break;
    case 'G':
      dump_fields(f, d, G_FIELDS, 0);
      dump_array(f, "raw", d + 5, HL_G_SAMPLES, 2);
      break;
    case 'M':
      fprintf(f, ",\"n\":%u,\"text\":", d[0]);
      dump_str(f, (const char *)d + 1, d[0]);
      break;
    case 'K':
      fprintf(f, ",\"seq\":%u,\"esp\":\"%s\"", d[0], esp);
      break;
    case 'R':
      dump_fields(f, p, R_FIELDS, 0);
      fputs(",\"text\":", f);
      dump_str(f, (const char *)p + HL_R_TEXT, p[HL_R_LEN]);
      fprintf(f, ",\"crc_ok\":%s", epd_crc8(p, n - 1) == p[n - 1] ? "true" : "false");
      break;
  }
  fputs("}\n", f);
}

// 'C': the phone came (phone 1) or went; 'W': it wrote line (restart: to an ESP32 that started again).
static void dump_phone(char type, int v, const char *line) {
  FILE *f = dump_file();
  if (!f) return;
  dump_start(f, type, NULL, 0);
  if (line) {
    fputs(",\"line\":", f);
    dump_str(f, line, strlen(line));
    fprintf(f, ",\"restart\":%s}\n", v ? "true" : "false");
  } else {
    fprintf(f, ",\"phone\":%d}\n", v);
  }
}

static int phone_mailbox(uint8_t *m, int n) {
  static uint8_t dumped[HL_MAILBOX_BYTES];  // the last mailbox dumped
  char b[160] = "";
  if (n != HL_MAILBOX_BYTES) return 0;
  memset(m, 0, HL_MAILBOX_BYTES);
  m[0] = 'R';
  if (phone_connected() != ph_was_on) {
    ph_was_on = phone_connected();
    out("PHONE", ph_was_on ? "connected (period 100 ms, streams 15)" : "disconnected");
    dump_phone('C', ph_was_on, NULL);
  }
  size_t k = 0;
  int more = 0;
  const char *l = phone_connected() ? phone_chunk(&k, &more) : NULL;
  if (phone_connected()) {
    m[HL_R_FLAGS] = HL_PHONE;
    m[HL_R_PERIOD] = 10;
    m[HL_R_STREAMS] = HL_ST_VOICE | HL_ST_SPECTRO | HL_ST_FIELD | HL_ST_EMG;
  }
  if (l) {
    if (!ph_seq && !ph_sent) dump_phone('W', phone_script[ph_at].quirk == 4, l);
    if (!ph_seq && !ph_sent && phone_script[ph_at].quirk == 4) ph_last = 0;
    if (!ph_seq) ph_seq = ++ph_last ? ph_last : ++ph_last;
    char text[HL_CMD_CHUNK + 1];
    memcpy(text, l + ph_sent, k);
    text[k] = 0;
    m[HL_R_FLAGS] |= HL_CMD | (more ? HL_MORE : 0);
    m[HL_R_SEQ] = ph_seq;
    m[HL_R_LEN] = (uint8_t)k;
    memcpy(m + HL_R_TEXT, text, k);
    snprintf(b, sizeof b, "R seq=%u%s \"%s\"", ph_seq, more ? " more" : "", text);
  }
  m[HL_MAILBOX_BYTES - 1] = epd_crc8(m, HL_MAILBOX_BYTES - 1);
  if (l && phone_script[ph_at].quirk == 3 && !ph_quirk) {
    ph_quirk = 1;
    m[HL_MAILBOX_BYTES - 1] ^= 0x5A;
    strcat(b, " garbled (bad crc)");
  }
  if (l) out("PHONE", b);
  if (memcmp(m, dumped, HL_MAILBOX_BYTES)) {
    dump_packet(m, HL_MAILBOX_BYTES, NULL);
    memcpy(dumped, m, HL_MAILBOX_BYTES);
  }
  return n;
}

// What the ESP32 did with the 'K': "took", "stale" (not the chunk in the mailbox), "lost".
static const char *phone_ack(uint8_t seq) {
  char b[80];
  const char *esp = "took";
  size_t k = 0;
  int more = 0;
  const char *l = phone_connected() ? phone_chunk(&k, &more) : NULL;
  snprintf(b, sizeof b, "K seq=%u", seq);
  if (!l || seq != ph_seq) {
    strcat(b, " (not the chunk in the mailbox)");
    esp = "stale";
  } else if (phone_script[ph_at].quirk == 2 && ph_chunks == 1 && !ph_quirk) {
    ph_quirk = 1;
    strcat(b, " lost: the chunk stays");
    esp = "lost";
  } else if (phone_script[ph_at].quirk == 1 && !ph_quirk) {
    ph_quirk = 1;
    strcat(b, ": served again");
    esp = "lost";
  } else {
    ph_seq = 0;
    ph_sent += k;
    ++ph_chunks;
    if (!more) ++ph_at, ph_sent = 0, ph_quirk = ph_chunks = 0;
  }
  out("PHONE", b);
  return esp;
}

static int s16(const uint8_t *p) { return (int16_t)hl_get16(p); }

// A packet from the Teensy: checked, decoded.
static int phone_packet(const uint8_t *p, int n) {
  static const char *const ACTIONS[] = {"NO_POWER", "HOMING", "CLOSING", "OPENING", "GRIPPING",
                                        "CHECK_HAND", "HOLDING", "OPEN", "MOTORS_OFF"};
  const int want = p[0] == 'T' ? 3 + HL_TELEMETRY_BYTES : p[0] == 'V' ? 2 + HL_VOICE_BYTES
                 : p[0] == 'F' ? 2 + HL_SPECTRO_BYTES : p[0] == 'H' ? 2 + HL_FIELD_BYTES : p[0] == 'G' ? 2 + HL_EMG_BYTES
                 : p[0] == 'K' ? 3 : n >= 2 ? 3 + p[1] : -1;
  if (n != want || (p[0] == 'M' && (p[1] == 0 || p[1] > HL_TEXT_MAX))) {
    out("!", "link packet of a wrong length");
    return 0;
  }
  if (epd_crc8(p, n - 1) != p[n - 1]) {
    out("!", "link packet with a bad crc");
    return 0;
  }
  if (rig_us < PHONE_ON * 1e6 || rig_us > (PHONE_OFF + 0.06) * 1e6)  // until the Teensy's next poll
    out("!", "link packet without a phone");
  char b[700];
  int k = 0;
  const uint8_t *d = p + 1;
  if (p[0] != 'K') dump_packet(p, n, NULL);
  switch (p[0]) {
    case 'K':
      dump_packet(p, n, phone_ack(p[1]));
      return 0;
    case 'M':
      for (int i = 0; i < p[1]; ++i) {
        const char c = (char)p[2 + i];
        if (c != '\n' && ph_text_n < (int)sizeof ph_text - 1) {
          ph_text[ph_text_n++] = c;
          continue;
        }
        ph_text[ph_text_n] = 0;
        snprintf(b, sizeof b, "M %s", ph_text);
        out("PHONE", b);
        ph_text_n = 0;
      }
      return 0;
    case 'T': {
      const uint8_t *t = p + 2;
      const uint32_t ms = hl_get16(t + HL_T_MS) | (uint32_t)hl_get16(t + HL_T_MS + 2) << 16;
      k = snprintf(b, sizeof b,
                   "T %u v%u act=%s elbow=%u in=0x%02X closure=%d B=%.2f battery=%d load=%u emg=%u/%u grip=%u/%u "
                   "heard=%d/%u",
                   ms, p[1], t[HL_T_ACTION] < 9 ? ACTIONS[t[HL_T_ACTION]] : "?", t[HL_T_ELBOW], t[HL_T_INPUTS],
                   t[HL_T_CLOSURE] == HL_NONE ? -1 : t[HL_T_CLOSURE], hl_get16(t + HL_T_FIELD) * 0.01,
                   t[HL_T_BATTERY] == HL_NONE ? -1 : t[HL_T_BATTERY], t[HL_T_LOAD], hl_get16(t + HL_T_EMG),
                   hl_get16(t + HL_T_EMG_THR), hl_get16(t + HL_T_GRIP), hl_get16(t + HL_T_GRIP_MAX),
                   t[HL_T_HEARD] == HL_NONE ? -1 : t[HL_T_HEARD], t[HL_T_HEARD_N]);
      // Per servo: id,link,mode,flags,deg x10,ref deg x10,limit deg x10,mA,ref mA,duty x10 (0.1 %),
      // torque mN*m,object mN*m,grip mN*m,volts x10,C,alarm
      for (int i = 0; i < HL_SERVOS; ++i) {
        const uint8_t *q = t + HL_T_SERVOS + i * HL_SERVO_BYTES;
        k += snprintf(b + k, sizeof b - k, " %u,%u,%d,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u", q[HL_S_ID], q[HL_S_LINK],
                      (int8_t)q[HL_S_MODE], q[HL_S_FLAGS], s16(q + HL_S_DEG), s16(q + HL_S_REF), s16(q + HL_S_LIMIT),
                      s16(q + HL_S_MA), s16(q + HL_S_REF_MA), s16(q + HL_S_DUTY), s16(q + HL_S_TORQUE),
                      s16(q + HL_S_OBJECT), s16(q + HL_S_GRIP), q[HL_S_VOLTS], q[HL_S_TEMP], q[HL_S_ALARM]);
      }
      break;
    }
    case 'V':
      k = snprintf(b, sizeof b, "V run=%u awake=%u level=%d peak=%d noise=%d threshold=%u p=", d[HL_V_RUN],
                   d[HL_V_AWAKE], (int8_t)d[HL_V_LEVEL], (int8_t)d[HL_V_PEAK], (int8_t)d[HL_V_NOISE],
                   d[HL_V_THRESHOLD]);
      for (int i = 0; i < HL_VOICE_CLASSES; ++i) k += snprintf(b + k, sizeof b - k, "%s%u", i ? "," : "", d[HL_V_PROBS + i]);
      break;
    case 'F': {
      int lo = 255, hi = 0;
      for (int i = 1; i < HL_SPECTRO_BYTES; ++i) lo = d[i] < lo ? d[i] : lo, hi = d[i] > hi ? d[i] : hi;
      k = snprintf(b, sizeof b, "F n=%u %d frames, %.1f..%.1f dB", d[0], HL_F_FRAMES, lo * 0.5 - 100, hi * 0.5 - 100);
      break;
    }
    case 'G': {
      int lo = 4095, hi = 0;
      for (int i = 0; i < HL_G_SAMPLES; ++i) {
        const int v = hl_get16(d + 5 + 2 * i);
        lo = v < lo ? v : lo, hi = v > hi ? v : hi;
      }
      k = snprintf(b, sizeof b, "G n=%u env=%u threshold=%u %d readings %d..%d", d[0], hl_get16(d + 1), hl_get16(d + 3),
                   HL_G_SAMPLES, lo, hi);
      break;
    }
    case 'H':
      k = snprintf(b, sizeof b, "H n=%u mT", d[0]);
      for (int i = 0; i < HL_H_SAMPLES; ++i)
        k += snprintf(b + k, sizeof b - k, " %.2f,%.2f,%.2f", s16(d + 1 + 6 * i) * 0.01, s16(d + 3 + 6 * i) * 0.01,
                      s16(d + 5 + 6 * i) * 0.01);
      break;
  }
  out("PHONE", b);
  return 0;
}
