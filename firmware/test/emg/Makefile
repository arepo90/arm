# Host test of lib/handin's EMG clench detector (hi_emg) on a simulated signal (emg.c).
#   make          build and run (out in ../../build/test/emg/)

B = ../../build/test/emg
CFLAGS = -std=gnu11 -O2 -Wall -Wextra -I../../lib/handin

run: $(B)/emg
	$(B)/emg

$(B)/emg: emg.c ../../lib/handin/handin.c ../../lib/handin/handin.h
	@mkdir -p $(B)
	$(CC) $(CFLAGS) emg.c ../../lib/handin/handin.c -lm -o $@

.PHONY: run
