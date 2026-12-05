// Host test: src/gfx.c against Adafruit GFX 1.12.6's GFXcanvas1 (ref.cpp). Every drawing call goes
// to both; the buffers (padding bits included), cursors and text bounds must match exactly. Draws
// del2's status screen (main.cpp's drawScreen) for several states, every character of both fonts,
// text across the edges, getTextBounds for many strings, then random calls in every rotation.
//   test [ops] [pbm]: ops random calls (default 200000); pbm: write the first screen there

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fonts/FreeSansBold9pt7b.h"
#include "gfx.h"

void ref_init(int16_t w, int16_t h);
uint8_t *ref_buffer(void);
void ref_set_rotation(uint8_t r);
void ref_fill_screen(uint16_t color);
void ref_pixel(int16_t x, int16_t y, uint16_t color);
void ref_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
void ref_hline(int16_t x, int16_t y, int16_t w, uint16_t color);
void ref_vline(int16_t x, int16_t y, int16_t h, uint16_t color);
void ref_set_font(int bold);
void ref_set_cursor(int16_t x, int16_t y);
void ref_set_text_color(uint16_t color);
void ref_set_text_wrap(bool wrap);
void ref_print(const char *s);
void ref_text_bounds(const char *s, int16_t x, int16_t y, int16_t *x1, int16_t *y1, uint16_t *w, uint16_t *h);
int16_t ref_width(void);
int16_t ref_height(void);
int16_t ref_cursor_x(void);
int16_t ref_cursor_y(void);

static gfx_t g;
static uint8_t buffer[16 * 250];
static int fails, checks;
static char last[160];  // the last call, for the failure message

static void fail(const char *what) {
  if (++fails <= 20) printf("FAIL  %s (after %s)\n", what, last);
}

static void check(void) {
  ++checks;
  if (memcmp(buffer, ref_buffer(), (g.raw_width + 7) / 8 * g.raw_height)) fail("buffers differ");
  if (g.cursor_x != ref_cursor_x() || g.cursor_y != ref_cursor_y()) fail("cursors differ");
  if (g.width != ref_width() || g.height != ref_height()) fail("sizes differ");
}

static void init(int16_t w, int16_t h) {
  memset(buffer, 0xA5, sizeof buffer);  // gfx_init must clear it, as GFXcanvas1 allocates it cleared
  gfx_init(&g, buffer, w, h);
  ref_init(w, h);
  snprintf(last, sizeof last, "init(%d, %d)", w, h);
  check();
}

// Each call, on both.
static void rotation(uint8_t r) { gfx_set_rotation(&g, r), ref_set_rotation(r); }
static void fill_screen(uint16_t c) { gfx_fill_screen(&g, c), ref_fill_screen(c); }
static void pixel(int16_t x, int16_t y, uint16_t c) { gfx_pixel(&g, x, y, c), ref_pixel(x, y, c); }
static void fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
  gfx_fill_rect(&g, x, y, w, h, c), ref_fill_rect(x, y, w, h, c);
}
static void hline(int16_t x, int16_t y, int16_t w, uint16_t c) {
  gfx_hline(&g, x, y, w, c), ref_hline(x, y, w, c);
}
static void vline(int16_t x, int16_t y, int16_t h, uint16_t c) {
  gfx_vline(&g, x, y, h, c), ref_vline(x, y, h, c);
}
static void font(int bold) { gfx_set_font(&g, bold ? &FreeSansBold9pt7b : NULL), ref_set_font(bold); }
static void cursor(int16_t x, int16_t y) { gfx_set_cursor(&g, x, y), ref_set_cursor(x, y); }
static void text_color(uint16_t c) { gfx_set_text_color(&g, c), ref_set_text_color(c); }
static void wrap(bool w) { gfx_set_text_wrap(&g, w), ref_set_text_wrap(w); }
static void print(const char *s) { gfx_print(&g, s), ref_print(s); }

static void bounds(const char *s, int16_t x, int16_t y, int16_t *x1, int16_t *y1, uint16_t *w, uint16_t *h) {
  int16_t rx1, ry1;
  uint16_t rw, rh;
  gfx_text_bounds(&g, s, x, y, x1, y1, w, h);
  ref_text_bounds(s, x, y, &rx1, &ry1, &rw, &rh);
  ++checks;
  if (*x1 != rx1 || *y1 != ry1 || *w != rw || *h != rh) {
    char what[160];
    snprintf(what, sizeof what,
             "bounds of \"%.40s\" at %d,%d (font %d, wrap %d): %d,%d %ux%u, Adafruit %d,%d %ux%u", s, x, y,
             g.font != NULL, g.wrap, *x1, *y1, *w, *h, rx1, ry1, rw, rh);
    fail(what);
  }
}

// main.cpp's printAligned().
static void aligned(int16_t left, int16_t width, int16_t y, const char *text, bool right) {
  int16_t x1, y1;
  uint16_t w, h;
  bounds(text, 0, y, &x1, &y1, &w, &h);
  cursor((right ? left + width - (int16_t)w : left + (width - (int16_t)w) / 2) - x1, y);
  print(text);
}

// main.cpp's drawScreen(), with its texts given.
typedef struct {
  const char *top, *time, *footer;
  const char *mode[3];
  bool active[3], online[3];
  const char *values[3][3];  // per servo: deg, N*m, mA
} scene_t;

static void draw_screen(const scene_t *s) {
  enum { bar = 13, label_w = 40, column_w = 70, head_top = 14, table_top = 29, row_h = 25 };
  const int16_t table_bottom = table_top + 3 * row_h;
  rotation(3);
  fill_screen(0);
  wrap(false);
  font(0);
  const int16_t width = g.width;
  fill_rect(0, 0, width, bar, 1);
  text_color(0);
  cursor(3, 3);
  print("BRAZO");
  aligned(0, width, 3, s->top, false);
  aligned(0, width - 3, 3, s->time, true);
  text_color(1);
  static const char *const labels[] = {"deg", "N*m", "mA"};
  for (int r = 0; r < 3; ++r) {
    cursor(3, table_top + r * row_h + 9);
    print(labels[r]);
  }
  hline(0, table_top - 1, width, 1);
  hline(0, table_bottom, width, 1);
  cursor(3, table_bottom + 4);
  print(s->footer);
  for (int i = 0; i < 3; ++i) {
    const int16_t x = label_w + i * column_w;
    char text[48];
    vline(x, bar, table_bottom - bar, 1);
    snprintf(text, sizeof text, "M%u %s", i + 1, s->mode[i]);
    if (!s->active[i]) fill_rect(x + 1, head_top, column_w - 1, table_top - 1 - head_top, 1);
    font(0);
    text_color(s->active[i] ? 1 : 0);
    aligned(x, column_w, head_top + 3, text, false);
    text_color(1);
    font(1);
    for (int r = 0; r < 3; ++r)
      aligned(x, column_w - 5, table_top + r * row_h + 18, s->online[i] ? s->values[i][r] : "--", true);
  }
  snprintf(last, sizeof last, "draw_screen(\"%s\")", s->top);
  check();
}

static const scene_t scenes[] = {
    {"LISTENING...",
     "1:02:03",
     "grip 0.25  emg off  elbow 45% paused",
     {"HOLD", "GRIP", "IDLE"},
     {1, 1, 0},
     {1, 1, 1},
     {{"-12.3", "0.25", "1234"}, {"87.0", "0.27", "980"}, {"0.0", "--", "--"}}},
    {"heard: close",
     "0:00:07",
     "grip 1.00  emg on  elbow off",
     {"CLOSE", "OPEN", "ELBOW"},
     {1, 1, 1},
     {1, 1, 1},
     {{"145.2", "-0.03", "12"}, {"-1234", "--", "0"}, {"9999", "1.50", "3250"}}},
    {"NO SERVO POWER (4.4V)",
     "123:59:59",
     "grip 0.25  emg off  elbow --",
     {"OFF", "OFF", "OFF"},
     {0, 0, 0},
     {0, 0, 0},
     {{0}}},
    {"say \"computer\"",
     "10:00:00",
     "grip 0.50  emg on  elbow cal?",
     {"CHECK", "HOME", "FIND"},
     {0, 1, 1},
     {1, 1, 1},
     {{"1.0", "--", "1"}, {"-0.5", "0.00", "88"}, {"360.0", "--", "--"}}},
    {"HOMING...",
     "0:01:00",
     "grip 0.25  emg off  elbow 100%",
     {"TORQ", "CAL", "?"},
     {1, 1, 1},
     {1, 0, 1},
     {{"-999.9", "-1.23", "-5"}, {0}, {"1000", "12.34", "65535"}}},
    {"CHECK HAND (M2)",
     "0:00:00",
     "voice off",
     {"HOLD", "IDLE", "HOLD"},
     {1, 0, 1},
     {1, 1, 1},
     {{"+-*/", "#$%&", "@^_|"}, {"~{}", "[]()", "<=>?"}, {"!'\"`", ",.;:", "AWMQ"}}},
};

static const char *const strings[] = {
    "BRAZO",
    "LISTENING...",
    "heard: close",
    "NO SERVO POWER (4.4V)",
    "1:02:03",
    "M1 HOLD",
    "M3 ELBOW",
    "-12.3",
    "0.25",
    "1234",
    "--",
    "grip 0.25  emg off  elbow 45% paused",
    "",
    " ",
    "  ",
    "deg",
    "N*m",
    "mA",
    "iIl1|",
    "W",
    "a\nbc",
    "two\nlines\n",
    "\r",
    "x\ry",
    "\n\n",
    "Wg_y",
    "~",
    "j",
    "100%",
    "say \"computer\"",
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789",
    "\x7f\x80\xa0\xaf\xb0\xb1\xff",
    "\x01\x1f",
};
#define N_STRINGS (int)(sizeof strings / sizeof strings[0])

static uint32_t rng = 12345;
static int rnd(int lo, int hi) {  // lo..hi
  rng ^= rng << 13, rng ^= rng >> 17, rng ^= rng << 5;
  return lo + (int)(rng % (uint32_t)(hi - lo + 1));
}

static void write_pbm(const char *path) {
  FILE *f = fopen(path, "wb");
  if (!f) return;
  fprintf(f, "P4\n%d %d\n", g.raw_width, g.raw_height);
  fwrite(buffer, 1, (g.raw_width + 7) / 8 * g.raw_height, f);
  fclose(f);
}

int main(int argc, char **argv) {
  const long ops = argc > 1 ? atol(argv[1]) : 200000;
  int16_t x1, y1;
  uint16_t w, h;

  // The status screen.
  init(122, 250);
  for (unsigned i = 0; i < sizeof scenes / sizeof scenes[0]; ++i) {
    draw_screen(&scenes[i]);
    if (i == 0 && argc > 2) write_pbm(argv[2]);
  }
  const int screen_fails = fails;

  // Every character: all 255 of the built-in font (the quirk above 175), and 0x01..0xFF in the
  // font (only 0x20..0x7E exist).
  for (int r = 0; r < 4; ++r) {
    rotation(r);
    for (int bold = 0; bold < 2; ++bold) {
      fill_screen(0);
      font(bold);
      wrap(true);
      text_color(1);
      cursor(0, bold ? 12 : 0);
      for (int c = 1; c < 256; ++c) {
        const char s[2] = {(char)c, 0};
        print(s);
        bounds(s, 5, 20, &x1, &y1, &w, &h);
      }
      snprintf(last, sizeof last, "every character, rotation %d, font %d", r, bold);
      check();
    }
  }

  // getTextBounds for the strings, both fonts, wrap on and off, here and there.
  for (int r = 0; r < 4; r += 3) {
    rotation(r);
    for (int bold = 0; bold < 2; ++bold) {
      font(bold);
      for (int wr = 0; wr < 2; ++wr) {
        wrap(wr);
        for (int i = 0; i < N_STRINGS; ++i)
          for (int x = -30; x <= 260; x += 29)
            for (int y = -20; y <= 260; y += 31) bounds(strings[i], x, y, &x1, &y1, &w, &h);
      }
    }
  }

  // Text across every edge.
  for (int r = 0; r < 4; ++r) {
    rotation(r);
    fill_screen(0);
    for (int bold = 0; bold < 2; ++bold) {
      font(bold);
      for (int wr = 0; wr < 2; ++wr) {
        wrap(wr);
        for (int x = -60; x <= 260; x += 7) {
          for (int y = -20; y <= 265; y += 9) {
            text_color((x + y) & 1);
            cursor(x, y);
            print(strings[(x * 7 + y) % 12 < 0 ? 0 : (x * 7 + y) % 12]);
          }
        }
        snprintf(last, sizeof last, "text across the edges, rotation %d, font %d, wrap %d", r, bold, wr);
        check();
      }
    }
  }

  // Random calls, on a canvas the screen's size and on one that is no multiple of 8.
  for (int canvas = 0; canvas < 2; ++canvas) {
    init(canvas ? 37 : 122, canvas ? 21 : 250);
    for (long i = 0; i < ops / 2; ++i) {
      const int a = rnd(-300, 300), b = rnd(-300, 300), c = rnd(-300, 300), d = rnd(-300, 300), col = rnd(0, 1);
      const int op = rnd(0, 12);
      switch (op) {
      case 0: rotation(rnd(0, 7)); break;
      case 1: fill_screen(col); break;
      case 2: pixel(a / 2, b / 2, col); break;
      case 3: fill_rect(a, b, c / 4, d / 4, col); break;
      case 4: fill_rect(a / 2, b / 2, c, d, col); break;
      case 5: hline(a, b / 2, c, col); break;
      case 6: vline(a / 2, b, c, col); break;
      case 7: font(rnd(0, 1)); break;
      case 8: cursor(a, b); break;
      case 9: text_color(col); break;
      case 10: wrap(col); break;
      case 11: print(strings[rnd(0, N_STRINGS - 1)]); break;
      case 12: bounds(strings[rnd(0, N_STRINGS - 1)], a, b, &x1, &y1, &w, &h); break;
      }
      snprintf(last, sizeof last, "random call %ld: op %d (%d, %d, %d, %d, %d), rotation %d", i, op, a, b, c,
               d, col, g.rotation);
      check();
      if (fails > 20) break;
    }
  }

  printf("%s  status screen: %zu states; %d comparisons in all, %d failed\n", fails ? "FAIL" : "ok   ",
         sizeof scenes / sizeof scenes[0], checks, fails);
  if (screen_fails) printf("FAIL  the status screen differs\n");
  return fails != 0;
}
