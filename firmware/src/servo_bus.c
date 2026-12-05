// The servo bus (servo_bus.h): LPUART3 single-wire on pin 17, polled, as the Teensy core's
// HardwareSerial in SERIAL_8N1_HALF_DUPLEX; and the STS packets exactly as lib/SCServo builds and
// checks them (SCS.cpp, SCSerial.cpp, with ../teensy's local changes).

#include "servo_bus.h"

#include "board.h"

#define INST_PING 0x01
#define INST_READ 0x02
#define INST_WRITE 0x03
#define INST_SYNC_WRITE 0x83

#define FIFO_SIZE 4  // the LPUART's transmit and receive FIFOs, in words
#define RX_COUNT(water) ((water) >> 24 & 7)
#define TX_COUNT(water) ((water) >> 8 & 7)

void servo_bus_init(void) {
  CCM_CCGR0 |= CCM_CCGR0_LPUART3(CCM_CCGR_ON);
  LPUART3_GLOBAL = LPUART_GLOBAL_RST;  // every register to its reset value (so it can run again)
  LPUART3_GLOBAL = 0;
  // Pin 17 = GPIO_AD_B1_06, ALT2 = LPUART3_TX, carries both directions (pin 16, RX4, is unused).
  // Fast slew, drive DSE 3, 200 MHz speed; the 22 kOhm pull-up holds the line high while no one
  // drives it.
  IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_06 = IOMUXC_PAD_SRE | IOMUXC_PAD_DSE(3) | IOMUXC_PAD_SPEED(3) |
                                        IOMUXC_PAD_PKE | IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3);
  IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_06 = 2;
  IOMUXC_LPUART3_TX_SELECT_INPUT = 0;  // the module's TX pin input from this pad
  LPUART3_BAUD = LPUART_BAUD_OSR(24 - 1) | LPUART_BAUD_SBR(1);  // 24 MHz / 24 / 1: 1 Mbps, as the core's search finds
  LPUART3_PINCFG = 0;
  LPUART3_FIFO |= LPUART_FIFO_TXFE | LPUART_FIFO_RXFE;  // 4 words each way: a 40 us stall loses nothing
  // Single wire: LOOPS + RSRC connect the receiver to the TX pin. While TXDIR is set the pin is
  // an output and the receiver is cut off from it (RT1060 RM, LPUART single-wire operation), so
  // our own bytes are never received; without TXDIR it listens.
  LPUART3_CTRL = LPUART_CTRL_TE | LPUART_CTRL_RE | LPUART_CTRL_LOOPS | LPUART_CTRL_RSRC;
}

// Drops what was received, and clears the receive errors (an overrun would stop reception).
static void flush_rx(void) {
  while (RX_COUNT(LPUART3_WATER)) (void)LPUART3_DATA;
  LPUART3_STAT |= LPUART_STAT_OR | LPUART_STAT_NF | LPUART_STAT_FE | LPUART_STAT_PF | LPUART_STAT_IDLE;
}

// As Serial4.write() then flush(): drives the line until the last stop bit is out. Then drops
// whatever came in (rFlushSCS()): the last reply's leftovers, and our own bytes had the receiver
// heard them. No servo can have begun to answer yet.
void servo_send(const uint8_t *data, int n) {
  LPUART3_CTRL |= LPUART_CTRL_TXDIR;
  for (int i = 0; i < n; ++i) {
    while (TX_COUNT(LPUART3_WATER) >= FIFO_SIZE) {
    }
    LPUART3_DATA = data[i];
  }
  // The FIFO empties into the shifter, then TC: transmitter idle.
  while (TX_COUNT(LPUART3_WATER) || !(LPUART3_STAT & LPUART_STAT_TC)) {
  }
  LPUART3_CTRL &= ~LPUART_CTRL_TXDIR;
  flush_rx();
}

// writeBuf() and wFlushSCS(): FF FF id len inst [reg data...] checksum. A PING has no
// parameters.
static void request(uint8_t id, uint8_t inst, uint8_t reg, const uint8_t *data, int n) {
  uint8_t p[6 + 256];
  const int params = inst == INST_PING ? 0 : 1 + n;
  p[0] = p[1] = 0xFF;
  p[2] = id;
  p[3] = (uint8_t)(params + 2);
  p[4] = inst;
  p[5] = reg;
  for (int i = 0; i < n; ++i) p[6 + i] = data[i];
  uint8_t sum = 0;
  for (int i = 2; i < 5 + params; ++i) sum += p[i];
  p[5 + params] = (uint8_t)~sum;
  servo_send(p, 6 + params);
}

// The next reply byte, or -1 after SERVO_TIMEOUT_US without one (readSCS's per-byte timeout).
static int get(void) {
  const uint32_t start = cycles();
  while (!RX_COUNT(LPUART3_WATER)) {
    if (cycles() - start > (uint32_t)((uint64_t)SERVO_TIMEOUT_US * F_CPU / 1000000)) return -1;
  }
  return LPUART3_DATA & 0xFF;
}

static bool get_n(uint8_t *b, int n) {
  for (int i = 0; i < n; ++i) {
    const int c = get();
    if (c < 0) return false;
    b[i] = (uint8_t)c;
  }
  return true;
}

// checkHead(): FF FF, after at most 9 other bytes.
static bool head(void) {
  uint8_t prev = 0;
  for (int skipped = 0;;) {
    const int c = get();
    if (c < 0) return false;
    if (c == 0xFF && prev == 0xFF) return true;
    prev = (uint8_t)c;
    if (++skipped > 10) return false;
  }
}

// A status packet without data (Ack(), Ping()): id 02 error checksum. Its ID, or -1.
static int status(void) {
  uint8_t b[4];
  if (!head() || !get_n(b, 4) || b[1] != 2 || (uint8_t) ~(b[0] + b[1] + b[2]) != b[3]) return -1;
  return b[0];
}

int servo_read(uint8_t id, uint8_t reg, uint8_t *data, int n) {
  const uint8_t len = (uint8_t)n;
  request(id, INST_READ, reg, &len, 1);
  uint8_t b[4];
  if (!head() || !get_n(b, 3) || b[0] != id || b[1] != n + 2 || !get_n(data, n) || !get_n(b + 3, 1)) return 0;
  uint8_t sum = b[0] + b[1] + b[2];
  for (int i = 0; i < n; ++i) sum += data[i];
  return (uint8_t)~sum == b[3] ? n : 0;
}

int servo_read_byte(uint8_t id, uint8_t reg) {
  uint8_t b;
  return servo_read(id, reg, &b, 1) == 1 ? b : -1;
}

int servo_read_word(uint8_t id, uint8_t reg) {
  uint8_t b[2];
  return servo_read(id, reg, b, 2) == 2 ? b[0] | b[1] << 8 : -1;
}

int servo_write(uint8_t id, uint8_t reg, const uint8_t *data, int n, bool ack) {
  request(id, INST_WRITE, reg, data, n);
  if (!ack || id == SERVO_BROADCAST) return 1;
  return status() == id;
}

int servo_write_byte(uint8_t id, uint8_t reg, uint8_t value, bool ack) {
  return servo_write(id, reg, &value, 1, ack);
}

int servo_write_word(uint8_t id, uint8_t reg, uint16_t value, bool ack) {
  const uint8_t b[2] = {(uint8_t)value, (uint8_t)(value >> 8)};
  return servo_write(id, reg, b, 2, ack);
}

void servo_sync_write(const uint8_t *ids, int count, uint8_t reg, const uint8_t *data, int len) {
  const int params = 2 + count * (len + 1);
  if (params + 2 > 255) return;  // more than one packet can say
  uint8_t p[256 + 6];
  int n = 0;
  p[n++] = 0xFF;
  p[n++] = 0xFF;
  p[n++] = SERVO_BROADCAST;
  p[n++] = (uint8_t)(params + 2);
  p[n++] = INST_SYNC_WRITE;
  p[n++] = reg;
  p[n++] = (uint8_t)len;
  for (int i = 0; i < count; ++i) {
    p[n++] = ids[i];
    for (int j = 0; j < len; ++j) p[n++] = data[i * len + j];
  }
  uint8_t sum = 0;
  for (int i = 2; i < n; ++i) sum += p[i];
  p[n++] = (uint8_t)~sum;
  servo_send(p, n);
}

int servo_ping(uint8_t id) {
  request(id, INST_PING, 0, 0, 0);
  const int got = status();
  return got >= 0 && (got == id || id == SERVO_BROADCAST) ? got : -1;
}
