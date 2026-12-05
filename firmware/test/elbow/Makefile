# Host test of lib/handctl's elbow mode (hc_elbow) on a simulated finger (elbow.c).
#   make          build and run (out in ../../build/test/elbow/)

B = ../../build/test/elbow
CFLAGS = -std=gnu11 -O2 -Wall -Wextra -I../../lib/handctl

run: $(B)/elbow
	$(B)/elbow

$(B)/elbow: elbow.c ../../lib/handctl/handctl.c ../../lib/handctl/handctl.h
	@mkdir -p $(B)
	$(CC) $(CFLAGS) elbow.c ../../lib/handctl/handctl.c -lm -o $@

.PHONY: run
