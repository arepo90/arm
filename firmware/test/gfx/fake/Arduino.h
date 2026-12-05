// Just enough of the Arduino core to compile Adafruit_GFX.cpp on the PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PROGMEM
inline float radians(float deg) { return deg * float(M_PI) / 180; }
class __FlashStringHelper;
class String {
public:
  size_t length() const { return 0; }
  const char *c_str() const { return ""; }
};
