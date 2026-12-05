// The simulated bus for test.cpp: LPUART3's registers as servo_bus.c uses them, the Serial4 calls
// SCServo makes, and between them the wire: what the host sends, and a servo's reply arriving byte
// by byte (10 us each at 1 Mbps) after the host lets go of the line.
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "board.h"

enum { WROTE = 0x100, PEEKED = 0x100000, EMPTY = 0x200000 };

uint8_t wire_sent[1 << 16];
int wire_nsent, wire_errors;
void (*wire_servo)(const uint8_t *packet, int n);  // answers with wire_queue()

static uint64_t now;  // CPU cycles
static uint8_t packet[1024], rx[1024];
static uint64_t rx_at[1024];
static int npacket, nrx, rx_pos;
static uint32_t regs[R_OTHER + 1], data_reg = EMPTY, txdir;

void wire_reset(void) {
  wire_nsent = npacket = nrx = rx_pos = 0;
  txdir = 0;
  data_reg = EMPTY;
}

uint32_t sim_cycles(void) { return (uint32_t)(now += 7); }
uint64_t wire_now(void) { return now; }

void wire_queue(uint8_t b, uint64_t after) {  // cycles after the previous byte (or now)
  rx_at[nrx] = (nrx > rx_pos && rx_at[nrx - 1] > now ? rx_at[nrx - 1] : now) + after;
  rx[nrx++] = b;
}

static int available(void) {
  int n = 0;
  while (rx_pos + n < nrx && rx_at[rx_pos + n] <= now) ++n;
  return n;
}

void wire_write(uint8_t b) {
  if (!npacket) {  // a new request: what is still on its way is lost (the receiver is off while we send)
    int n = rx_pos + available();
    nrx = n;
  }
  packet[npacket++] = b;
  wire_sent[wire_nsent++] = b;
  now += 1512;
}

void wire_flush(void) {
  if (npacket && wire_servo) wire_servo(packet, npacket);
  npacket = 0;
}

int wire_read(void) {
  now += 151;
  return available() ? rx[rx_pos++] : -1;
}

// The registers. A DATA access is seen at the next access of any register: a written value, or the
// byte offered for reading, which is then taken.
volatile uint32_t *sim_reg(int r) {
  now += 3;
  if (data_reg < WROTE) {
    if (!(txdir & LPUART_CTRL_TXDIR)) ++wire_errors;  // sent with the line not driven
    wire_write(data_reg);
  } else if (data_reg & PEEKED) {
    ++rx_pos;
  }
  data_reg = EMPTY;
  const uint32_t dir = regs[R_CTRL] & LPUART_CTRL_TXDIR;
  if (txdir && !dir) wire_flush();
  txdir = dir;
  switch (r) {
  case R_DATA:
    data_reg = available() ? PEEKED | rx[rx_pos] : EMPTY | LPUART_DATA_RXEMPT;
    return &data_reg;
  case R_WATER: {
    const int n = available();
    regs[R_WATER] = (uint32_t)(n < 4 ? n : 4) << 24;  // and the transmit FIFO always empty
    break;
  }
  case R_STAT:
    regs[R_STAT] = LPUART_STAT_TC | LPUART_STAT_TDRE;
    break;
  }
  return &regs[r];
}

// What servo_bus_init() must leave: 1 Mbps (OSR 24, SBR 1 from 24 MHz), single wire, FIFOs on.
bool wire_init_ok(void) {
  const uint32_t baud = LPUART_BAUD_OSR(23) | LPUART_BAUD_SBR(1),
                 ctrl = LPUART_CTRL_TE | LPUART_CTRL_RE | LPUART_CTRL_LOOPS | LPUART_CTRL_RSRC,
                 fifo = LPUART_FIFO_TXFE | LPUART_FIFO_RXFE;
  if (regs[R_BAUD] == baud && regs[R_CTRL] == ctrl && (regs[R_FIFO] & fifo) == fifo) return true;
  printf("FAIL  init: BAUD 0x%08X CTRL 0x%08X FIFO 0x%08X\n", regs[R_BAUD], regs[R_CTRL], regs[R_FIFO]);
  return false;
}
