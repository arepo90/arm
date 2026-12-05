// A 1-bit drawing canvas: the subset of Adafruit GFX's GFXcanvas1 the status screen uses, drawing
// the same pixels (the 6 x 8 built-in font, and Adafruit GFX fonts such as FreeSansBold9pt7b).
// The buffer is rows of (width + 7) / 8 bytes, most significant bit first, 1 = ink.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Adafruit GFX font format (gfxfont.h), so its font headers work unchanged.
typedef struct {
  uint16_t bitmapOffset;
  uint8_t width, height;
  uint8_t xAdvance;
  int8_t xOffset, yOffset;
} GFXglyph;

typedef struct {
  uint8_t *bitmap;
  GFXglyph *glyph;
  uint16_t first, last;
  uint8_t yAdvance;
} GFXfont;

typedef struct {
  uint8_t *buffer;
  int16_t raw_width, raw_height;  // as allocated
  int16_t width, height;          // as rotated
  uint8_t rotation;               // 0..3, quarter turns clockwise
  int16_t cursor_x, cursor_y;
  uint16_t text_color;
  bool wrap;
  const GFXfont *font;  // NULL: the built-in 6 x 8 font (cursor y is the top; with a font, the baseline)
} gfx_t;

void gfx_init(gfx_t *g, uint8_t *buffer, int16_t width, int16_t height);
void gfx_set_rotation(gfx_t *g, uint8_t r);
void gfx_fill_screen(gfx_t *g, uint16_t color);
void gfx_pixel(gfx_t *g, int16_t x, int16_t y, uint16_t color);
void gfx_fill_rect(gfx_t *g, int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
void gfx_hline(gfx_t *g, int16_t x, int16_t y, int16_t w, uint16_t color);
void gfx_vline(gfx_t *g, int16_t x, int16_t y, int16_t h, uint16_t color);

void gfx_set_font(gfx_t *g, const GFXfont *font);
void gfx_set_cursor(gfx_t *g, int16_t x, int16_t y);
void gfx_set_text_color(gfx_t *g, uint16_t color);  // transparent background
void gfx_set_text_wrap(gfx_t *g, bool wrap);
void gfx_print(gfx_t *g, const char *text);
// The box text would cover printed at (x, y): Adafruit's getTextBounds().
void gfx_text_bounds(gfx_t *g, const char *text, int16_t x, int16_t y, int16_t *x1, int16_t *y1, uint16_t *w,
                     uint16_t *h);
