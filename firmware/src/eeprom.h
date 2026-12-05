// The Teensy 4.1's EEPROM emulation in flash (4284 bytes), in the Teensy core's own format, so
// settings saved by the Arduino build read back here, and the other way round. Writing a sector
// erases and programs flash with interrupts off (tens of ms): never while the servos are driven.
#pragma once

#include <stdint.h>

#define EEPROM_SIZE 4284

void eeprom_read(uint32_t addr, void *data, uint32_t n);
void eeprom_write(uint32_t addr, const void *data, uint32_t n);  // writes only the bytes that differ
