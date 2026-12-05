// Fake EEPROM on the rig's.
#pragma once
#include "Arduino.h"

class EEPROMClass {
public:
  template <typename T> T &get(int idx, T &t) { memcpy(&t, rig_eeprom() + idx, sizeof t); return t; }
  template <typename T> const T &put(int idx, const T &t) { memcpy(rig_eeprom() + idx, &t, sizeof t); return t; }
};
extern EEPROMClass EEPROM;
