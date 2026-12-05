# Voice pipeline on the Teensy against the PC (needs the Teensy, running test/hw/kws.c):
#   make -C test/kws [RAW=<48 kHz int16 file>]
# builds the PC side (pc.c), runs both on the same audio and compares every network run
# (compare.py). The default audio (audio48k.raw, the words in audio_words.txt) is the del2 host
# simulation's: spoken commands over room noise.
RAW ?= audio48k.raw
B = ../../build/test/kws
NN = ../../lib/CMSIS-NN

run: $(B)/pc
	$(B)/pc $(RAW) > $(B)/pc.txt
	python3 compare.py $(RAW) $(B)/pc.txt $(B)/teensy.txt

$(B)/pc: pc.c pipe.h ../../lib/kws/kws.c
	@mkdir -p $(B)
	gcc -std=c11 -O2 -Wall -I../../lib/kws -I$(NN)/Include -DCMSIS_NN_USE_SINGLE_ROUNDING \
	  pc.c ../../lib/kws/kws.c $(NN)/Source/*/*.c -lm -o $@

.PHONY: run
