# Differential host test of src/main.c: it and the Arduino original (../teensy/src/del2/main.cpp)
# run on the same rig (rig.c: simulated time, servos with a tendon plant, USB script, EEPROM,
# display, hall sensor, EMG, voice events) and must print the same output: every USB line, LED
# change and the EEPROM image. The original is built with its own libraries (SCServo, Adafruit
# GFX, ../teensy/lib/handin: its EMG detector) on a fake Teensy core (orig/); src/main.c with fakes
# of the driver interfaces (new.c, fake/board.h) and the real src/gfx.c.
#
# src/main.c has moved on from the original on purpose (2026-11-23: the elbow as an analog input
# with the grip growing with the bend, voice priority and the elbow's takeover rule, a new screen
# flipped 180 deg; 2026-11-28: the EMG detector, two lines set by hand instead of an adaptive
# threshold; the voice words: only open, close, point, hold and stop act, so rig.c's shared scripts
# leave out release, rest and the digits, and hold and stop keep the elbow out until another
# command, `make hold` below). Both outputs go through mask.awk, which leaves out only what that changed:
#   all     the e-ink frames (FRAME lines; `make frames` dumps both as PBM files to look at); the
#           help's '# word <...>' line; info's '# M<n> encoder angle' lines and the open angles'
#           EEPROM record (since 2026-11-28; `make quick` below); '# buzz:' lines (src/main.c is
#           built with -DBUZZ_DUTY=0: the buzz changes no duty here); the
#           EMG pin in the `emg` reply (14 in the original, 38 since 2026-11-27: A14 on ADC2); the
#           '# M<n> calibration: N of 16 points measured ...' lines (since 2026-11-27: the rig's
#           calibrations leave some points to the straight lines). The EMG detector's numbers: the
#           emg_env and emg_thr fields of S lines, the level and threshold in '# emg ...' lines (the
#           `emg` reply, info, '# emg: clench'), the note after 'OK emg on', the P lines of the
#           settings only one of them has (emg_ratio, emg_min, emg_rise; emg_clench, emg_relax),
#           and in the EEPROM image the saved record's EMG settings (bytes 676..715) and its CRC
#           (748..751). The clenches act at the same time in both.
#   A       at 80 s the replies to 'set emg_relax' and 'set emg_clench' (P and OK set; the
#           original: ERR set, unknown name). From 87.4 s (the elbow drives M3): M3's group and
#           hall_follow in S lines, '# hall: paused/following' lines (new wording; the elbow now
#           waits for the arm fully bent after a usb command), '# M3' lines (contact, let go, lost;
#           M3 parks at 96 s, the original's elbow had taken it).
#   B       '# display:' lines without their times, at the end (the new screen's frame schedule
#           retries the display 1 s earlier). (From 2026-11-23 to 28 also the elbow's M1 from
#           12.65 s: after the voice stop with the arm fully bent it took the hand; since the stop
#           keeps it out until another command, as the original's waited for the arm straight.)
#   C       nothing else: identical.
# Lines with ' ! ' (lock or bus misuse) fail the test unmasked.
#
#   make [END=102]          build both, run, diff (out in ../../build/test/main/; the masked
#                           outputs are the .cmp files there), then the phone test
#   make run               only the comparison
#   make phone             the phone link, src/main.c alone (below; phone.txt and frames_phone/ there)
#   make hold              the voice words and hold, src/main.c alone (below; hold.txt there)
#   make emg               the EMG clench after the elbow and voice, src/main.c alone (below; emg.txt there)
#   make quick             power-up from the encoder angles, src/main.c alone (below; quick_*.txt there)
#   make frames            also dump both firmwares' frames as PBM files there
#   make fixture           the phone link's fixture for the other sides' tests (below)
#
# The phone link (src/hand_link.h) changes nothing in run's outputs: the rig's display doesn't
# answer reads, so the mailbox polls fail without a word. In every session rig.c fails (' ! ') a
# write to the display's ESP32 less than 2 ms after the last one and a read less than 1 ms after one.

TEENSY = ../../../teensy
GFX = $(TEENSY)/.pio/libdeps/del2/Adafruit GFX Library
SCS = $(TEENSY)/lib/SCServo
B = ../../build/test/main
END ?= 102
CFLAGS = -std=gnu11 -O2 -Wall -Wno-unused-function -I. -I../../lib/handctl -I../../lib/handin
LIBS = $(B)/rig.o $(B)/handctl.o $(B)/handin.o
ORIG_LIBS = $(B)/rig.o $(B)/handctl.o $(B)/handin_orig.o

all: run phone hold emg quick

# Variant A: a session from the PC; variants B and C: power-up from A's saved settings, with
# faults (rig.c).
run: $(B)/orig $(B)/new
	RIG_EEPROM_OUT=$(B)/eeprom_a.bin $(B)/orig $(END) > $(B)/orig.txt
	$(B)/new $(END) > $(B)/new.txt
	@$(call compare,orig,new,A,-v t=87.4 -v m=3 -v e=80)
	RIG_VARIANT=B RIG_EEPROM_IN=$(B)/eeprom_a.bin $(B)/orig 40 > $(B)/orig_b.txt
	RIG_VARIANT=B RIG_EEPROM_IN=$(B)/eeprom_a.bin $(B)/new 40 > $(B)/new_b.txt
	@$(call compare,orig_b,new_b,B,-v disp=1)
	RIG_VARIANT=C RIG_EEPROM_IN=$(B)/eeprom_a.bin $(B)/orig 32 > $(B)/orig_c.txt
	RIG_VARIANT=C RIG_EEPROM_IN=$(B)/eeprom_a.bin $(B)/new 32 > $(B)/new_c.txt
	@$(call compare,orig_c,new_c,C,)

# $(1), $(2): the outputs (.txt); $(3): the variant; $(4): mask.awk's variables for it.
compare = echo "variant $(3): $$(grep -c ' USB ' $(B)/$(1).txt) USB lines, $$(grep -c ' FRAME ' $(B)/$(1).txt) frames"; \
  if grep -q " ! " $(B)/$(1).txt $(B)/$(2).txt; then grep " ! " $(B)/$(1).txt $(B)/$(2).txt | head; exit 1; fi; \
  awk $(4) -f mask.awk $(B)/$(1).txt > $(B)/$(1).cmp; awk $(4) -f mask.awk $(B)/$(2).txt > $(B)/$(2).cmp; \
  if cmp -s $(B)/$(1).cmp $(B)/$(2).cmp; then echo "ok: identical output, $$(diff $(B)/$(1).txt $(B)/$(1).cmp | grep -c '^<') of its lines masked"; \
  else diff $(B)/$(1).cmp $(B)/$(2).cmp | head -40; echo "FAIL: outputs differ"; exit 1; fi

frames: $(B)/orig $(B)/new
	mkdir -p $(B)/frames_orig $(B)/frames_new
	RIG_FRAMES=$(B)/frames_orig $(B)/orig $(END) > /dev/null
	RIG_FRAMES=$(B)/frames_new $(B)/new $(END) > /dev/null

# The phone link: src/main.c alone with the display's ESP32 emulated with a phone on it (RIG_PHONE=1,
# rig.c: a scripted session, every packet decoded as PHONE lines); phone.awk checks the output.
phone: $(B)/new
	mkdir -p $(B)/frames_phone
	RIG_PHONE=1 RIG_FRAMES=$(B)/frames_phone $(B)/new 7.5 > $(B)/phone.txt
	awk -f phone.awk $(B)/phone.txt

# The voice words and hold: src/main.c alone, the elbow from `hall fake` (RIG_VARIANT=H, rig.c: script_h,
# voice_h); hold.awk checks what the hand did: hold and stop freeze it, whatever the arm does,
# until another command; point; the words without an action.
hold: $(B)/new
	RIG_VARIANT=H $(B)/new 21 > $(B)/hold.txt
	awk -f hold.awk $(B)/hold.txt

# The EMG clench: src/main.c alone, the elbow from `hall fake` (RIG_VARIANT=E, rig.c: script_e, rig_adc());
# emg.awk checks each clench opened a closed hand (also one the elbow closed) and closed an open one
# (also one the elbow opened after a voice close), as voice's open and close.
emg: $(B)/new
	RIG_VARIANT=E $(B)/new 20 > $(B)/emg.txt
	awk -f emg.awk $(B)/emg.txt

# Power-up from the encoder angles: src/main.c alone (RIG_VARIANT=Q, R, S, rig.c). Q powers up with
# src/main.c's variant A settings (homeall at power-up keeps each servo's open angle), then sets
# autostart 2 and saves; R powers up from that with the fingers part-closed, S also with M3's tendon
# slipped. quick.awk checks quick start found the fingers by their encoder angles and opened them.
quick: $(B)/new
	RIG_EEPROM_OUT=$(B)/eeprom_a_new.bin $(B)/new $(END) > /dev/null
	RIG_VARIANT=Q RIG_EEPROM_IN=$(B)/eeprom_a_new.bin RIG_EEPROM_OUT=$(B)/eeprom_q.bin $(B)/new 31 > $(B)/quick_q.txt
	RIG_VARIANT=R RIG_EEPROM_IN=$(B)/eeprom_q.bin $(B)/new 8 > $(B)/quick_r.txt
	RIG_VARIANT=S RIG_EEPROM_IN=$(B)/eeprom_q.bin $(B)/new 8 > $(B)/quick_s.txt
	awk -f quick.awk $(B)/quick_q.txt $(B)/quick_r.txt $(B)/quick_s.txt

# The phone link's fixture for the app's, the bridge's and the ESP32's tests (their copies are checked
# in): the phone session's packets, mailboxes and phone events (rig.c's RIG_PHONE_DUMP), of 'T', 'V',
# 'F', 'H' and 'G' only the first of each second and those from 6.3 s (the EMG clench).
FIXTURES = ../../../companion/test/fixtures ../../../pantalla/test/host/fixtures
fixture: $(B)/new
	RIG_PHONE=1 RIG_PHONE_DUMP=$(B)/phone.jsonl $(B)/new 7.5 > /dev/null
	awk -F'"' '$$4 !~ /^[TVFHG]$$/ || substr($$7, 2) + 0 >= 6.3 || !seen[$$4, int(substr($$7, 2))]++' \
	  $(B)/phone.jsonl > $(B)/phone_fixture.jsonl
	for d in $(FIXTURES); do mkdir -p $$d && cp $(B)/phone_fixture.jsonl $$d/phone.jsonl; done

$(B)/%.o: %.c rig.h ../../src/hand_link.h ../../src/epd_link.h
	@mkdir -p $(B)
	$(CC) $(CFLAGS) -c $< -o $@
$(B)/handctl.o: ../../lib/handctl/handctl.c
	@mkdir -p $(B)
	$(CC) $(CFLAGS) -c $< -o $@
$(B)/handin.o: ../../lib/handin/handin.c
	@mkdir -p $(B)
	$(CC) $(CFLAGS) -c $< -o $@
$(B)/handin_orig.o: $(TEENSY)/lib/handin/handin.c
	@mkdir -p $(B)
	$(CC) -std=gnu11 -O2 -Wall -I$(TEENSY)/lib/handin -c $< -o $@

# src/main.c is copied, so its "board.h" is fake/board.h rather than the one beside it.
$(B)/new: new.c rig_kws.c fake/board.h ../../src/main.c ../../src/gfx.c ../../src/*.h $(LIBS)
	cp ../../src/main.c $(B)/main.c
	$(CC) $(CFLAGS) -DHALL_BUS=I2C_BUS1 -DHALL_OPEN_MT=0.0f -DHALL_CLOSED_MT=0.0f -DBUZZ_DUTY=0 -Wno-unused-parameter -iquote fake -I$(B) -I../../src -I../../lib/kws \
	  new.c rig_kws.c ../../src/gfx.c $(LIBS) -lm -o $@

$(B)/orig: orig/*.h orig/orig.cpp rig_kws.c $(TEENSY)/src/del2/main.cpp $(ORIG_LIBS)
	$(CC) $(CFLAGS) -DKWS_VOCAB_COMMANDS -I$(TEENSY)/lib/kws -c rig_kws.c -o $(B)/rig_kws_orig.o
	$(CXX) -std=c++17 -O2 -DARDUINO=10819 -DKWS_VOCAB_COMMANDS -w -Iorig -I. -I$(SCS) -I../../lib/handctl \
	  -I$(TEENSY)/lib/handin -I$(TEENSY)/lib/kws -I"$(GFX)" orig/orig.cpp "$(GFX)/Adafruit_GFX.cpp" $(SCS)/SCS.cpp \
	  $(SCS)/SCSerial.cpp $(SCS)/SMS_STS.cpp $(B)/rig_kws_orig.o $(ORIG_LIBS) -lm -o $@

.PHONY: all run phone hold emg quick frames fixture
