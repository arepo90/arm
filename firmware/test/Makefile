# Host tests (gcc on the PC): make -C test, or make test from the top.
#   eeprom  src/eeprom.c against the Teensy core's eeprom.c on a simulated flash
#   servo   src/servo_bus.c against lib/SCServo on a simulated wire
#   gfx     src/gfx.c against Adafruit GFX, pixel for pixel
#   main    src/main.c against ../teensy/src/del2/main.cpp on a simulated hand: identical output
#   elbow   lib/handctl's elbow mode (hc_elbow) on a simulated finger with objects: contact, grip, let go
#   emg     lib/handin's EMG clench detector (hi_emg) on a simulated signal: lines, hold, re-arm, refractory
# hw/ holds the hardware test programs (make APP=test/hw/<name>.c upload from the top); kws/ compares the
# voice pipeline on the Teensy (running hw/kws.c) with the PC: make -C test/kws.
all:
	$(MAKE) -C eeprom
	$(MAKE) -C servo
	$(MAKE) -C gfx
	$(MAKE) -C main
	$(MAKE) -C elbow
	$(MAKE) -C emg

.PHONY: all
