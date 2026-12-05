// The 1-bit canvas (gfx.h): Adafruit GFX 1.12.6's GFXcanvas1 and the Adafruit_GFX text code it
// inherits, for text size 1 and a transparent background, with the same clipping, rotations,
// line paths and font quirks, so it draws the same pixels.

#include "gfx.h"

#include <string.h>

#include "fonts/glcdfont.h"

static int row_bytes(const gfx_t *g) { return (g->raw_width + 7) / 8; }

void gfx_init(gfx_t *g, uint8_t *buffer, int16_t width, int16_t height) {
  *g = (gfx_t){.buffer = buffer, .raw_width = width, .raw_height = height, .width = width, .height = height,
               .text_color = 0xFFFF, .wrap = true};
  memset(buffer, 0, row_bytes(g) * height);
}

void gfx_set_rotation(gfx_t *g, uint8_t r) {
  g->rotation = r & 3;
  g->width = g->rotation & 1 ? g->raw_height : g->raw_width;
  g->height = g->rotation & 1 ? g->raw_width : g->raw_height;
}

void gfx_fill_screen(gfx_t *g, uint16_t color) {
  memset(g->buffer, color ? 0xFF : 0, row_bytes(g) * g->raw_height);
}

void gfx_pixel(gfx_t *g, int16_t x, int16_t y, uint16_t color) {
  if (x < 0 || y < 0 || x >= g->width || y >= g->height) return;
  int16_t t;
  switch (g->rotation) {
  case 1:
    t = x;
    x = g->raw_width - 1 - y;
    y = t;
    break;
  case 2:
    x = g->raw_width - 1 - x;
    y = g->raw_height - 1 - y;
    break;
  case 3:
    t = x;
    x = y;
    y = g->raw_height - 1 - t;
    break;
  }
  uint8_t *p = &g->buffer[x / 8 + y * row_bytes(g)];
  if (color) *p |= 0x80 >> (x & 7);
  else *p &= ~(0x80 >> (x & 7));
}

// Lines in buffer coordinates, already clipped.
static void raw_vline(gfx_t *g, int16_t x, int16_t y, int16_t h, uint16_t color) {
  const int n = row_bytes(g);
  const uint8_t bit = 0x80 >> (x & 7);
  uint8_t *p = &g->buffer[x / 8 + y * n];
  for (int i = 0; i < h; ++i, p += n) *p = color ? *p | bit : *p & ~bit;
}

static void raw_hline(gfx_t *g, int16_t x, int16_t y, int16_t w, uint16_t color) {
  uint8_t *p = &g->buffer[x / 8 + y * row_bytes(g)];
  for (int left = w, at = x & 7; left > 0; at = 0, ++p) {  // byte by byte: at = first bit in it
    const int k = left < 8 - at ? left : 8 - at;
    const uint8_t mask = (uint8_t)(0xFF >> at) & (uint8_t)(0xFF << (8 - at - k));
    *p = color ? *p | mask : *p & ~mask;
    left -= k;
  }
}

// Rotated, a vertical line is a buffer row in rotations 1 and 3 (GFXcanvas1::drawFastVLine).
void gfx_vline(gfx_t *g, int16_t x, int16_t y, int16_t h, uint16_t color) {
  if (h < 0) {
    h *= -1;
    y -= h - 1;
    if (y < 0) {
      h += y;
      y = 0;
    }
  }
  if (x < 0 || x >= g->width || y >= g->height || y + h - 1 < 0) return;
  if (y < 0) {
    h += y;
    y = 0;
  }
  if (y + h > g->height) h = g->height - y;
  int16_t t;
  switch (g->rotation) {
  case 0:
    raw_vline(g, x, y, h, color);
    break;
  case 1:
    t = x;
    x = g->raw_width - 1 - y;
    y = t;
    x -= h - 1;
    raw_hline(g, x, y, h, color);
    break;
  case 2:
    x = g->raw_width - 1 - x;
    y = g->raw_height - 1 - y;
    y -= h - 1;
    raw_vline(g, x, y, h, color);
    break;
  case 3:
    t = x;
    x = y;
    y = g->raw_height - 1 - t;
    raw_hline(g, x, y, h, color);
    break;
  }
}

void gfx_hline(gfx_t *g, int16_t x, int16_t y, int16_t w, uint16_t color) {
  if (w < 0) {
    w *= -1;
    x -= w - 1;
    if (x < 0) {
      w += x;
      x = 0;
    }
  }
  if (y < 0 || y >= g->height || x >= g->width || x + w - 1 < 0) return;
  if (x < 0) {
    w += x;
    x = 0;
  }
  if (x + w >= g->width) w = g->width - x;
  int16_t t;
  switch (g->rotation) {
  case 0:
    raw_hline(g, x, y, w, color);
    break;
  case 1:
    t = x;
    x = g->raw_width - 1 - y;
    y = t;
    raw_vline(g, x, y, w, color);
    break;
  case 2:
    x = g->raw_width - 1 - x;
    y = g->raw_height - 1 - y;
    x -= w - 1;
    raw_hline(g, x, y, w, color);
    break;
  case 3:
    t = x;
    x = y;
    y = g->raw_height - 1 - t;
    y -= w - 1;
    raw_vline(g, x, y, w, color);
    break;
  }
}

// Column by column, as Adafruit_GFX::fillRect.
void gfx_fill_rect(gfx_t *g, int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  for (int16_t i = x; i < x + w; i++) gfx_vline(g, i, y, h, color);
}

// ---- Text --------------------------------------------------------------------
// Switching between the built-in font (cursor at the top) and a font (at the baseline) moves the
// cursor by 6.
void gfx_set_font(gfx_t *g, const GFXfont *font) {
  if (font && !g->font) g->cursor_y += 6;
  else if (!font && g->font) g->cursor_y -= 6;
  g->font = font;
}

void gfx_set_cursor(gfx_t *g, int16_t x, int16_t y) {
  g->cursor_x = x;
  g->cursor_y = y;
}

void gfx_set_text_color(gfx_t *g, uint16_t color) { g->text_color = color; }
void gfx_set_text_wrap(gfx_t *g, bool wrap) { g->wrap = wrap; }

static void draw_char(gfx_t *g, int16_t x, int16_t y, unsigned char c) {
  const uint16_t color = g->text_color;
  if (!g->font) {
    if (x >= g->width || y >= g->height || x + 6 - 1 < 0 || y + 8 - 1 < 0) return;
    if (c >= 176) c++;  // Adafruit's 'classic' charset (not cp437): skips one character
    for (int8_t i = 0; i < 5; i++) {
      uint8_t line = glcdfont[c * 5 + i];
      for (int8_t j = 0; j < 8; j++, line >>= 1)
        if (line & 1) gfx_pixel(g, x + i, y + j, color);
    }
    return;
  }
  const GFXglyph *glyph = &g->font->glyph[c - g->font->first];
  const uint8_t *bitmap = g->font->bitmap;
  uint16_t bo = glyph->bitmapOffset;
  uint8_t bits = 0, bit = 0;
  for (uint8_t yy = 0; yy < glyph->height; yy++) {
    for (uint8_t xx = 0; xx < glyph->width; xx++) {
      if (!(bit++ & 7)) bits = bitmap[bo++];
      if (bits & 0x80) gfx_pixel(g, x + glyph->xOffset + xx, y + glyph->yOffset + yy, color);
      bits <<= 1;
    }
  }
}

static void write_char(gfx_t *g, uint8_t c) {
  const GFXfont *f = g->font;
  if (c == '\n') {
    g->cursor_x = 0;
    g->cursor_y += f ? f->yAdvance : 8;
  } else if (c == '\r') {
  } else if (!f) {
    if (g->wrap && g->cursor_x + 6 > g->width) {
      g->cursor_x = 0;
      g->cursor_y += 8;
    }
    draw_char(g, g->cursor_x, g->cursor_y, c);
    g->cursor_x += 6;
  } else if (c >= f->first && c <= f->last) {
    const GFXglyph *glyph = &f->glyph[c - f->first];
    if (glyph->width > 0 && glyph->height > 0) {
      if (g->wrap && g->cursor_x + (glyph->xOffset + glyph->width) > g->width) {
        g->cursor_x = 0;
        g->cursor_y += f->yAdvance;
      }
      draw_char(g, g->cursor_x, g->cursor_y, c);
    }
    g->cursor_x += glyph->xAdvance;
  }
}

void gfx_print(gfx_t *g, const char *text) {
  while (*text) write_char(g, (uint8_t)*text++);
}

// Adafruit_GFX::charBounds: one character's box into min/max, and the cursor (x, y) moved past it.
static void char_bounds(gfx_t *g, uint8_t c, int16_t *x, int16_t *y, int16_t *minx, int16_t *miny,
                        int16_t *maxx, int16_t *maxy) {
  const GFXfont *f = g->font;
  if (c == '\n') {
    *x = 0;
    *y += f ? f->yAdvance : 8;
  } else if (c == '\r') {
  } else if (!f) {
    if (g->wrap && *x + 6 > g->width) {
      *x = 0;
      *y += 8;
    }
    const int x2 = *x + 6 - 1, y2 = *y + 8 - 1;
    if (x2 > *maxx) *maxx = x2;
    if (y2 > *maxy) *maxy = y2;
    if (*x < *minx) *minx = *x;
    if (*y < *miny) *miny = *y;
    *x += 6;
  } else if (c >= f->first && c <= f->last) {
    const GFXglyph *glyph = &f->glyph[c - f->first];
    if (g->wrap && *x + (glyph->xOffset + glyph->width) > g->width) {
      *x = 0;
      *y += f->yAdvance;
    }
    const int16_t x1 = *x + glyph->xOffset, y1 = *y + glyph->yOffset, x2 = x1 + glyph->width - 1,
                  y2 = y1 + glyph->height - 1;
    if (x1 < *minx) *minx = x1;
    if (y1 < *miny) *miny = y1;
    if (x2 > *maxx) *maxx = x2;
    if (y2 > *maxy) *maxy = y2;
    *x += glyph->xAdvance;
  }
}

void gfx_text_bounds(gfx_t *g, const char *text, int16_t x, int16_t y, int16_t *x1, int16_t *y1, uint16_t *w,
                     uint16_t *h) {
  int16_t minx = 0x7FFF, miny = 0x7FFF, maxx = -1, maxy = -1;
  *x1 = x;
  *y1 = y;
  *w = *h = 0;
  while (*text) char_bounds(g, (uint8_t)*text++, &x, &y, &minx, &miny, &maxx, &maxy);
  if (maxx >= minx) {
    *x1 = minx;
    *w = maxx - minx + 1;
  }
  if (maxy >= miny) {
    *y1 = miny;
    *h = maxy - miny + 1;
  }
}
