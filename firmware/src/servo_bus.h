// The ST3215 servo bus: LPUART3 as a single-wire half-duplex UART on pin 17 (TX4), and the
// Feetech STS packet protocol (README section 8 of ../teensy). Replaces the Arduino build's
// Serial4 + lib/SCServo with the same packets and the same checks.
//
// Blocking and polled (no interrupts): call from the control interrupt, or from loop() inside a
// control_lock(). Every reply byte must arrive within SERVO_TIMEOUT_US of the one before it (the
// first within that of the request's end), as SCServo's IOTimeOut = 1 ms (which waited 1-2 ms).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SERVO_TIMEOUT_US 1500
#define SERVO_BROADCAST 0xFE

void servo_bus_init(void);  // 1 Mbps

// Sends bytes as they are (a packet built by hand) and waits until the last stop bit is out.
void servo_send(const uint8_t *data, int n);

// READ: reg..reg+n-1 into data. Returns n, or 0 if there was no valid reply (timeout, another
// ID, wrong length, bad checksum).
int servo_read(uint8_t id, uint8_t reg, uint8_t *data, int n);
int servo_read_byte(uint8_t id, uint8_t reg);  // the value, or -1
int servo_read_word(uint8_t id, uint8_t reg);  // little-endian, raw (sign bits untouched), or -1

// WRITE. With ack, waits for the status packet: 1 if it came (and was valid), 0 if not. Without
// (servos with response level 0, or broadcast), returns 1 once sent.
int servo_write(uint8_t id, uint8_t reg, const uint8_t *data, int n, bool ack);
int servo_write_byte(uint8_t id, uint8_t reg, uint8_t value, bool ack);
int servo_write_word(uint8_t id, uint8_t reg, uint16_t value, bool ack);

// SYNC_WRITE to the broadcast ID: per servo ids[i], len bytes from data + i * len. No reply.
void servo_sync_write(const uint8_t *ids, int count, uint8_t reg, const uint8_t *data, int len);

// PING: the ID that answered, or -1.
int servo_ping(uint8_t id);
