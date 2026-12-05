# Host test: src/servo_bus.c against lib/SCServo on a simulated bus (test.cpp, wire.c).
#   make [SEQ=n]

SCS ?= $(HOME)/brazo/teensy/lib/SCServo
B = ../../build/test/servo
SEQ ?= 100000
# servo_bus.c is copied first, so its "board.h" is fake/board.h rather than the one beside it.
CFLAGS = -std=gnu11 -O2 -Wall -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast \
         -Ifake -I../../src -I../../include

run: $(B)/test
	$(B)/test $(SEQ)

$(B)/test: test.cpp wire.c ../../src/servo_bus.c ../../src/servo_bus.h $(wildcard fake/*.h) $(wildcard $(SCS)/*)
	@mkdir -p $(B)
	cp ../../src/servo_bus.c $(B)/servo_bus.c
	$(CC) $(CFLAGS) -c $(B)/servo_bus.c -o $(B)/servo_bus.o
	$(CC) $(CFLAGS) -c wire.c -o $(B)/wire.o
	$(CXX) -std=c++17 -O2 -w -DARDUINO=100 -Ifake -I"$(SCS)" -c $(SCS)/SCS.cpp -o $(B)/SCS.o
	$(CXX) -std=c++17 -O2 -w -DARDUINO=100 -Ifake -I"$(SCS)" -c $(SCS)/SCSerial.cpp -o $(B)/SCSerial.o
	$(CXX) -std=c++17 -O2 -w -DARDUINO=100 -Ifake -I"$(SCS)" -c $(SCS)/SMS_STS.cpp -o $(B)/SMS_STS.o
	$(CXX) -std=c++17 -O2 -Wall -DARDUINO=100 -Ifake -I../../src -I"$(SCS)" \
	  -c test.cpp -o $(B)/test.o
	$(CXX) $(B)/test.o $(B)/servo_bus.o $(B)/wire.o $(B)/SCS.o $(B)/SCSerial.o $(B)/SMS_STS.o -o $@

.PHONY: run
