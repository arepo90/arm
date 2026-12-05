// The reference: Adafruit GFX's own GFXcanvas1, behind C functions for test.c.
#include <Adafruit_GFX.h>
#include <Fonts/FreeSansBold9pt7b.h>

static GFXcanvas1 *c;

extern "C" {
void ref_init(int16_t w, int16_t h) {
  delete c;
  c = new GFXcanvas1(w, h);
}
uint8_t *ref_buffer(void) { return c->getBuffer(); }
void ref_set_rotation(uint8_t r) { c->setRotation(r); }
void ref_fill_screen(uint16_t color) { c->fillScreen(color); }
void ref_pixel(int16_t x, int16_t y, uint16_t color) { c->drawPixel(x, y, color); }
void ref_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  c->fillRect(x, y, w, h, color);
}
void ref_hline(int16_t x, int16_t y, int16_t w, uint16_t color) { c->drawFastHLine(x, y, w, color); }
void ref_vline(int16_t x, int16_t y, int16_t h, uint16_t color) { c->drawFastVLine(x, y, h, color); }
void ref_set_font(int bold) { c->setFont(bold ? &FreeSansBold9pt7b : nullptr); }
void ref_set_cursor(int16_t x, int16_t y) { c->setCursor(x, y); }
void ref_set_text_color(uint16_t color) { c->setTextColor(color); }
void ref_set_text_wrap(bool wrap) { c->setTextWrap(wrap); }
void ref_print(const char *s) { c->print(s); }
void ref_text_bounds(const char *s, int16_t x, int16_t y, int16_t *x1, int16_t *y1, uint16_t *w, uint16_t *h) {
  c->getTextBounds(s, x, y, x1, y1, w, h);
}
int16_t ref_width(void) { return c->width(); }
int16_t ref_height(void) { return c->height(); }
int16_t ref_cursor_x(void) { return c->getCursorX(); }
int16_t ref_cursor_y(void) { return c->getCursorY(); }
}
