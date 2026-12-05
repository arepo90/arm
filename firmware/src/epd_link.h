// I2C link from the Teensy to the ESP32 on the DFRobot DFR0676 e-ink display (2.13", 250 x 122,
// SSD1680). The C version of ../common/EpdLink.h, whose receiving side the display's firmware
// (../pantalla) uses: the two must stay the same.
//
// The Teensy renders the whole screen; the ESP32 only copies the pixels into the panel and
// refreshes it. A frame is the panel's RAM image: EPD_ROWS rows of EPD_ROW_BYTES bytes, most
// significant bit first, a set bit is black; only the first EPD_VISIBLE_COLUMNS bits of each row
// are on the glass.
//
// Packets (the Teensy writes, the ESP32 never answers):
//   chunk  'C', frame, index, EPD_CHUNK_BYTES pixel bytes, crc   index 0..EPD_CHUNKS-1, in order
//   show   'S', frame, flags, crc                                after the last chunk
// crc is the CRC-8 (polynomial 0x07) of the bytes before it. A frame is shown only if all its
// chunks arrived intact; otherwise the panel keeps the previous picture.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define EPD_ADDRESS 0x42
#define EPD_BUS_HZ 400000
#define EPD_VISIBLE_COLUMNS 122
#define EPD_ROWS 250
#define EPD_ROW_BYTES 16
#define EPD_FRAME_BYTES (EPD_ROWS * EPD_ROW_BYTES)  // 4000
#define EPD_CHUNK_BYTES 80
#define EPD_CHUNKS (EPD_FRAME_BYTES / EPD_CHUNK_BYTES)  // 50
#define EPD_FLAG_FULL_REFRESH 0x01  // clears e-ink ghosting; the panel flashes for ~4 s
#define EPD_PACKET_BYTES (3 + EPD_CHUNK_BYTES + 1)  // must fit the ESP32 Wire buffer (128)

static inline uint8_t epd_crc8(const uint8_t *p, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; ++i) c = c & 0x80 ? (uint8_t)(c << 1 ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// Packet `index` of a frame (0..EPD_CHUNKS-1 are the chunks, EPD_CHUNKS is the show packet).
// Returns its length.
static inline size_t epd_packet(const uint8_t *pixels, uint8_t frame, uint8_t index, uint8_t flags,
                                uint8_t out[EPD_PACKET_BYTES]) {
  size_t n;
  if (index < EPD_CHUNKS) {
    out[0] = 'C';
    out[1] = frame;
    out[2] = index;
    memcpy(out + 3, pixels + (size_t)index * EPD_CHUNK_BYTES, EPD_CHUNK_BYTES);
    n = 3 + EPD_CHUNK_BYTES;
  } else {
    out[0] = 'S';
    out[1] = frame;
    out[2] = flags;
    n = 3;
  }
  out[n] = epd_crc8(out, n);
  return n + 1;
}
