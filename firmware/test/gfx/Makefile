# Host test: src/gfx.c against Adafruit GFX's own GFXcanvas1 (test.c, ref.cpp).
#   make [OPS=n]     (the first status screen is left in build/test/gfx/screen.pbm)

GFX ?= $(HOME)/brazo/teensy/.pio/libdeps/del2/Adafruit GFX Library
B = ../../build/test/gfx
OPS ?= 200000

run: $(B)/test
	$(B)/test $(OPS) $(B)/screen.pbm

$(B)/test: test.c ref.cpp ../../src/gfx.c ../../src/gfx.h $(wildcard ../../src/fonts/*.h fake/*.h)
	@mkdir -p $(B)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -I../../src -c test.c -o $(B)/test.o
	$(CC) -std=gnu11 -O2 -Wall -Wextra -I../../src -c ../../src/gfx.c -o $(B)/gfx.o
	$(CXX) -std=c++17 -O2 -DARDUINO=10819 -Ifake -I"$(GFX)" -c ref.cpp -o $(B)/ref.o
	$(CXX) -std=c++17 -O2 -DARDUINO=10819 -Ifake -I"$(GFX)" -c "$(GFX)/Adafruit_GFX.cpp" -o $(B)/Adafruit_GFX.o
	$(CXX) $(B)/test.o $(B)/gfx.o $(B)/ref.o $(B)/Adafruit_GFX.o -o $@

.PHONY: run
