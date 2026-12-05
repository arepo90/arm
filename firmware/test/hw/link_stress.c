// Stress test of I2C bus 4 (pins 24 SCL / 25 SDA, internal pull-ups only), the display's ESP32 (0x42)
// and the TMAG5273 hall sensor (0x35) on it, to compare 400 kHz (del2's speed) with 1 MHz:
// make APP=test/hw/link_stress.c upload, then python3 test/hw/link_stress.py (400 kHz, 1 MHz,
// 400 kHz again, and a table), or open the USB serial port and type the commands (help).
// A run repeats, as fast as it goes: a 'T' telemetry packet (hand_link.h: 100 bytes, dummy values
// that change every packet, a valid crc), a 'K' packet (3 bytes, seq 0: no command chunk has it),
// a read of the TMAG5273's identity (DEVICE_ID 0x0D = 1 or 2, then the manufacturer ID 0x0E/0x0F =
// 0x5449) and, every 2 ms, a read of the ESP32's 32-byte mailbox ('R' and its crc). Never an e-ink
// packet ('C', 'S': the panel would refresh); nothing on the servo bus (the servos keep whatever
// they had: start it with them free or at zero duty, as an upload by del2 leaves them).
// "irq on": a 500 Hz interrupt that holds the CPU 1 ms each time, as del2's control cycle (the
// servo bus) does: a transfer then stops mid-packet with SCL held low, as in the firmware.
// Each second a line with that second's counts: writes acknowledged / NACK (address or data:
// i2c.c tells them apart no more) / other (stuck, arbitration, 50 ms timeout); mailbox reads
// intact / bad (crc, not 'R') / short; TMAG reads right / wrong; bytes moved per second; the 'T'
// write's average and longest time, and its bits over that time (eff: the real bit rate, below
// the set speed when the pull-ups are slow to raise SCL: the master waits for it); the longest
// transaction of any kind. "= run" at the end of a run, "==" the totals per speed since reset.
// The ESP32 checks every packet's crc and counts the bad ones: read its count (serial log, the
// app's status) before and after a run; only it sees a packet corrupted on the way in.
// Expect at 400 kHz: no errors, 'T' 2.3 ms or more (909 bits; more while the pull-ups raise SCL).
// At 1 MHz the ESP32 must run its slave at 1 MHz too (its Wire.begin speed sets when it drives and
// samples SDA: at 400 kHz 0.5 us after each SCL edge, about a whole 1 MHz half period); a mailbox
// read (the ESP32 drives SDA) is where that shows first.

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "hand_link.h"
#include "i2c.h"
#include "usb_serial.h"

#define TMAG 0x35
#define MAILBOX_MS 2
#define T_BITS ((1 + 2 + HL_TELEMETRY_BYTES + 1) * 9)  // a 'T' write: address, 'T', version, payload, crc

static const uint32_t speeds[3] = {100000, 400000, 1000000};

typedef struct {
  uint32_t ms;
  uint32_t w_ok, w_nack, w_other;  // 'T' and 'K' writes
  uint32_t r_ok, r_bad, r_short;   // mailbox reads
  uint32_t h_ok, h_bad;            // TMAG identity reads
  uint32_t bytes;                  // written and acknowledged, or read and right
  uint32_t t_n, t_max, max;        // 'T' writes timed; the longest 'T', the longest of all (cycles)
  uint64_t t_sum;
} stats;

static stats sec, run, total[3];
static int speed = 1, run_speed;  // index into speeds
static bool running;
static volatile bool irq_load;
static uint32_t runs, run_start, run_ms, sec_start, last_mailbox, gap_us, packets;

// Only while a console is connected: a run must not wait for USB.
static void print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void print(const char *fmt, ...) {
  if (!usb_serial_connected()) return;
  char s[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(s, sizeof s, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof s - 1) n = sizeof s - 1;
  const uint32_t start = millis();
  for (const char *p = s; n > 0 && millis() - start < 1000;) {
    const int k = usb_serial_write(p, n);
    p += k, n -= k;
  }
}

static uint32_t us(uint64_t c) { return (uint32_t)(c / (F_CPU / 1000000)); }

static void add(stats *a, const stats *b) {
  a->ms += b->ms;
  a->w_ok += b->w_ok, a->w_nack += b->w_nack, a->w_other += b->w_other;
  a->r_ok += b->r_ok, a->r_bad += b->r_bad, a->r_short += b->r_short;
  a->h_ok += b->h_ok, a->h_bad += b->h_bad;
  a->bytes += b->bytes;
  a->t_n += b->t_n, a->t_sum += b->t_sum;
  if (b->t_max > a->t_max) a->t_max = b->t_max;
  if (b->max > a->max) a->max = b->max;
}

// head, then the counts: "<head>: writes .. nack .. other .. | mailbox .. bad .. short .. | ...".
static void print_stats(const char *head, const stats *s) {
  const uint32_t t_avg = s->t_n ? (uint32_t)(s->t_sum / s->t_n) : 0;
  print("%s: writes %lu nack %lu other %lu | mailbox %lu bad %lu short %lu | tmag %lu bad %lu | %lu B/s"
        " | T %lu/%lu us eff %lu kHz | max %lu us\r\n",
        head, (unsigned long)s->w_ok, (unsigned long)s->w_nack, (unsigned long)s->w_other, (unsigned long)s->r_ok,
        (unsigned long)s->r_bad, (unsigned long)s->r_short, (unsigned long)s->h_ok, (unsigned long)s->h_bad,
        (unsigned long)((uint64_t)s->bytes * 1000 / (s->ms ? s->ms : 1)), (unsigned long)us(t_avg),
        (unsigned long)us(s->t_max), (unsigned long)(t_avg ? (uint64_t)T_BITS * F_CPU / 1000 / t_avg : 0),
        (unsigned long)us(s->max));
}

static void print_run(void) {
  char head[48];
  snprintf(head, sizeof head, "= run %lu %lu kHz %lu.%lu s", (unsigned long)runs,
           (unsigned long)(speeds[run_speed] / 1000), (unsigned long)(run.ms / 1000), (unsigned long)(run.ms / 100 % 10));
  print_stats(head, &run);
}

static void print_totals(void) {
  for (int i = 0; i < 3; ++i) {
    if (!total[i].ms) continue;
    char head[48];
    snprintf(head, sizeof head, "== %lu kHz %lu.%lu s", (unsigned long)(speeds[i] / 1000),
             (unsigned long)(total[i].ms / 1000), (unsigned long)(total[i].ms / 100 % 10));
    print_stats(head, &total[i]);
  }
}

// del2's control cycle, as a load: about 1 ms of every 2.
static void control(void) {
  if (irq_load) delay_us(1000);
}

// Cycles since c; keeps the longest.
static uint32_t timed(uint32_t c) {
  const uint32_t d = cycles() - c;
  if (d > sec.max) sec.max = d;
  return d;
}

static void write_packet(const uint8_t *p, int n) {
  const uint32_t c = cycles();
  const int r = i2c_write(I2C_BUS4, EPD_ADDRESS, p, n, true);
  const uint32_t d = timed(c);
  if (r == I2C_OK) {
    ++sec.w_ok, sec.bytes += n;
    if (p[0] == 'T') {
      ++sec.t_n, sec.t_sum += d;
      if (d > sec.t_max) sec.t_max = d;
    }
  } else if (r == I2C_ADDR_NACK || r == I2C_DATA_NACK) {
    ++sec.w_nack;
  } else {
    ++sec.w_other;
  }
}

static void write_t(void) {
  uint8_t p[3 + HL_TELEMETRY_BYTES];
  p[0] = 'T', p[1] = HL_VERSION;
  for (int i = 0; i < HL_TELEMETRY_BYTES; ++i) p[2 + i] = (uint8_t)(packets + i * 29);  // every bit pattern goes by
  hl_put32(p + 2 + HL_T_MS, millis());
  p[2 + HL_TELEMETRY_BYTES] = epd_crc8(p, 2 + HL_TELEMETRY_BYTES);
  ++packets;
  write_packet(p, sizeof p);
}

static void write_k(void) {
  uint8_t p[3] = {'K', 0};
  p[2] = epd_crc8(p, 2);
  write_packet(p, sizeof p);
}

static void read_mailbox(void) {
  uint8_t m[HL_MAILBOX_BYTES];
  const uint32_t c = cycles();
  const int got = i2c_read(I2C_BUS4, EPD_ADDRESS, m, sizeof m);
  timed(c);
  if (got < (int)sizeof m) ++sec.r_short;
  else if (m[0] != 'R' || epd_crc8(m, sizeof m - 1) != m[sizeof m - 1]) ++sec.r_bad;
  else ++sec.r_ok, sec.bytes += sizeof m;
}

static void read_tmag(void) {
  const uint8_t reg = 0x0D;  // DEVICE_ID, then MANUFACTURER_ID LSB and MSB (the TMAG5273 auto-increments)
  uint8_t id[3] = {0};
  const uint32_t c = cycles();
  const bool ok = i2c_write(I2C_BUS4, TMAG, &reg, 1, false) == I2C_OK && i2c_read(I2C_BUS4, TMAG, id, 3) == 3;
  timed(c);
  static uint32_t shown_run;  // the first wrong read of each run is printed, raw
  if (ok && ((id[0] & 3) == 1 || (id[0] & 3) == 2) && id[1] == 0x49 && id[2] == 0x54) {
    ++sec.h_ok, sec.bytes += 4;
  } else {
    ++sec.h_bad;
    if (shown_run != runs) {
      shown_run = runs;
      print("# tmag: %s, read %02X %02X %02X\r\n", ok ? "wrong ID" : "no answer", id[0], id[1], id[2]);
    }
  }
}

// Closes the second: into the run, and (show) printed with the time into the run.
static void end_second(bool show) {
  sec.ms = millis() - sec_start;
  sec_start += sec.ms;
  if (show) {
    char head[32];
    snprintf(head, sizeof head, "%lu kHz %lu s", (unsigned long)(speeds[run_speed] / 1000),
             (unsigned long)((sec_start - run_start + 500) / 1000));
    print_stats(head, &sec);
  }
  add(&run, &sec);
  memset(&sec, 0, sizeof sec);
}

static void end_run(void) {
  end_second(false);
  add(&total[run_speed], &run);
  running = false;
  print_run();
  print_totals();
}

static void help(void) {  // a print() per line: it takes 255 characters at most
  print("# speed 100|400|1000   bus 4 at that speed (not during a run)\r\n");
  print("# run [seconds]        stress the bus (default 10 s): a line a second, a summary at the end\r\n");
  print("# stop                 end the run now\r\n");
  print("# gap <us>             a pause after each round (default 0: as fast as it goes)\r\n");
  print("# irq on|off           a 500 Hz interrupt busy 1 ms each time, as del2's control cycle (default off)\r\n");
  print("# help\r\n");
  print("# A round: 'T' (100 bytes) and 'K' (3) to the ESP32 0x42, the TMAG5273's ID (0x35, 1 + 3 bytes);\r\n");
  print("# every %d ms the ESP32's mailbox (32). writes: acknowledged / NACK / other (stuck, timeout);\r\n",
        MAILBOX_MS);
  print("# mailbox: intact / bad crc or not 'R' / short; tmag: right ID / not; T: average/longest 'T'\r\n");
  print("# write, eff its bit rate; max: the longest transaction. The ESP32 counts the packets it rejects.\r\n");
}

static void banner(void) {
  print("# link_stress: I2C bus 4 (pins 24/25), ESP32 0x%02X, TMAG5273 0x%02X; %lu kHz, gap %lu us, irq %s, %lu runs\r\n",
        EPD_ADDRESS, TMAG, (unsigned long)(speeds[speed] / 1000), (unsigned long)gap_us, irq_load ? "on" : "off",
        (unsigned long)runs);
  help();
  if (running) print("# run %lu is on\r\n", (unsigned long)runs);
  else if (runs) print_run();
  print_totals();
}

static void command(char *line) {
  const char *cmd = strtok(line, " \t");
  const char *arg = strtok(NULL, " \t");
  const long v = arg ? strtol(arg, NULL, 10) : -1;
  if (!cmd) return;
  if (!strcmp(cmd, "speed")) {
    int i = 0;
    while (i < 3 && (long)speeds[i] / 1000 != v) ++i;
    if (running) print("ERR speed: run %lu is on\r\n", (unsigned long)runs);
    else if (i == 3) print("ERR speed: 100, 400 or 1000 (kHz)\r\n");
    else {
      speed = i;
      i2c_init(I2C_BUS4, speeds[speed]);
      print("OK speed %ld kHz\r\n", v);
    }
  } else if (!strcmp(cmd, "run")) {
    const long s = arg ? v : 10;
    if (running) print("ERR run: run %lu is on\r\n", (unsigned long)runs);
    else if (s < 1 || s > 3600) print("ERR run: 1 to 3600 seconds\r\n");
    else {
      memset(&sec, 0, sizeof sec);
      memset(&run, 0, sizeof run);
      ++runs, run_speed = speed, running = true;
      run_ms = (uint32_t)s * 1000;
      run_start = sec_start = last_mailbox = millis();
      print("OK run %lu: %lu kHz, %ld s, gap %lu us, irq %s\r\n", (unsigned long)runs,
            (unsigned long)(speeds[speed] / 1000), s, (unsigned long)gap_us, irq_load ? "on" : "off");
    }
  } else if (!strcmp(cmd, "stop")) {
    if (running) end_run();
    print("OK stop\r\n");
  } else if (!strcmp(cmd, "gap") && v >= 0 && v <= 100000) {
    gap_us = v;
    print("OK gap %lu us\r\n", (unsigned long)gap_us);
  } else if (!strcmp(cmd, "irq") && arg && (!strcmp(arg, "on") || !strcmp(arg, "off"))) {
    irq_load = !strcmp(arg, "on");
    print("OK irq %s\r\n", arg);
  } else if (!strcmp(cmd, "help")) {
    help();
    print("OK help\r\n");
  } else {
    print("ERR %s: unknown, or a bad value (help)\r\n", cmd);
  }
}

static void read_usb(void) {
  static char line[64];
  static int n;
  for (int c; (c = usb_serial_read()) >= 0;) {
    if (c == '\n' || c == '\r') {
      line[n] = '\0';
      if (n) command(line);
      n = 0;
    } else if (n < (int)sizeof line - 1) {
      line[n++] = (char)c;
    }
  }
}

int main(void) {
  led_init();
  usb_init();
  i2c_init(I2C_BUS4, speeds[speed]);
  control_timer_start(control, 2000);
  bool connected = false;
  for (;;) {
    led_set(millis() / (running ? 100 : 500) % 2);
    if (usb_serial_connected() != connected) {
      connected = !connected;
      if (connected) {
        if (!running) delay_ms(100);  // the terminal settles
        banner();
      }
    }
    read_usb();
    if (!running) continue;
    write_t();
    read_tmag();
    write_k();
    if (millis() - last_mailbox >= MAILBOX_MS) {
      last_mailbox = millis();
      read_mailbox();
    }
    if (gap_us) delay_us(gap_us);
    if (millis() - sec_start >= 1000) end_second(true);
    if (millis() - run_start >= run_ms) end_run();
  }
}
