# Host test: src/eeprom.c against the Teensy core's eeprom.c (test.c).
#   make [SEED=n] [OPS=n]

CORE ?= $(HOME)/.platformio/packages/framework-arduinoteensy/cores/teensy4
B = ../../build/test/eeprom
SEED ?= 1
OPS ?= 40000
# The core's copy of the flash where test.c maps it.
CFLAGS = -std=gnu11 -O2 -Wall -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -Ifake -I../../src \
         -DFLASH_BASEADDR=0x507C0000 -DFLASH_SECTORS=63

run: $(B)/test
	$(B)/test $(SEED) $(OPS)

# The core's file is copied first, so its "imxrt.h" is fake/imxrt.h rather than the one beside it.
$(B)/test: test.c ../../src/eeprom.c ../../src/eeprom.h $(CORE)/eeprom.c $(wildcard fake/*.h fake/*/*.h)
	@mkdir -p $(B)
	cp $(CORE)/eeprom.c $(B)/core_eeprom.c
	$(CC) $(CFLAGS) test.c ../../src/eeprom.c $(B)/core_eeprom.c -o $@

.PHONY: run
