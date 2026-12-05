// ../teensy/src/del2/main.cpp on the rig.
#include "Arduino.h"
#include "Audio.h"
#include "EEPROM.h"
#include "Wire.h"

FakeUsb Serial;
RigBus Serial4;
TwoWire Wire(1), Wire2(4);
EEPROMClass EEPROM;

#include "../../../../teensy/src/del2/main.cpp"

int main(int argc, char **argv) {
  rig_run(setup, loop, argc > 1 ? atof(argv[1]) : 75);
  return 0;
}
