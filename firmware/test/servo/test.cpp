// Host test: src/servo_bus.c against lib/SCServo (SMS_STS on Serial4, IOTimeOut 1 ms, as del2 sets
// it up), both on the same simulated wire (wire.c). Random sequences of reads, writes with and
// without acknowledgement, pings and sync writes, answered by a simulated servo that sometimes
// answers wrong: junk before the header, another ID, a wrong length or checksum, a reply cut short,
// a pause in it (0.5 ms: still fine; 3 ms: too late), no reply. Both must send the same bytes and
// return the same results.
//   test [sequences]

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SMS_STS.h>

extern "C" {
#include "servo_bus.h"
extern uint8_t wire_sent[];
extern int wire_nsent, wire_errors;
extern void (*wire_servo)(const uint8_t *packet, int n);
void wire_reset(void);
void wire_queue(uint8_t b, uint64_t after);
uint64_t wire_now(void);
bool wire_init_ok(void);
}

static uint32_t rng;
static int rnd(int lo, int hi) {  // lo..hi
  rng ^= rng << 13, rng ^= rng >> 17, rng ^= rng << 5;
  return lo + (int)(rng % (uint32_t)(hi - lo + 1));
}

static const uint64_t US = 151;  // cycles (about)

// The servo: answers PING, READ (made-up register contents) and WRITE (if it acknowledges),
// spoiled now and then.
static bool acks;
static void servo(const uint8_t *p, int n) {
  if (n < 6 || p[0] != 0xFF || p[1] != 0xFF) return;
  const uint8_t id = p[2] == 0xFE ? 1 : p[2], inst = p[4];
  uint8_t r[300];
  int m = 0;
  r[m++] = 0xFF, r[m++] = 0xFF, r[m++] = id;
  if (inst == 0x02) {
    const int len = p[6];
    r[m++] = (uint8_t)(len + 2);
    r[m++] = rnd(0, 3) ? 0 : (uint8_t)rnd(1, 255);
    for (int i = 0; i < len; ++i) r[m++] = (uint8_t)(p[5] * 37 + i * 11);
  } else if (inst == 0x01 || (inst == 0x03 && acks && p[2] != 0xFE)) {
    r[m++] = 2;
    r[m++] = rnd(0, 3) ? 0 : (uint8_t)rnd(1, 255);
  } else {
    return;
  }
  uint8_t sum = 0;
  for (int i = 2; i < m; ++i) sum += r[i];
  r[m++] = (uint8_t)~sum;
  int junk = 0, gap_at = -1;
  uint64_t gap = 0;
  switch (rnd(0, 15)) {
  case 0: junk = rnd(1, 12); break;
  case 1: r[2] ^= (uint8_t)rnd(1, 255); break;
  case 2: r[3] ^= (uint8_t)rnd(1, 255); break;
  case 3: r[m - 1] ^= (uint8_t)rnd(1, 255); break;
  case 4: m = rnd(0, m - 1); break;
  case 5: gap_at = rnd(0, m - 1), gap = 500 * US; break;
  case 6: gap_at = rnd(0, m - 1), gap = 3000 * US; break;
  case 7: return;
  }
  for (int i = 0; i < junk; ++i) wire_queue(rnd(0, 1) ? 0xFF : (uint8_t)rnd(0, 255), 10 * US);
  for (int i = 0; i < m; ++i) wire_queue(r[i], (i == gap_at ? gap : 0) + (i ? 10 : 20) * US);
}

// One random sequence of calls, with one implementation or the other; results[] gets what each
// call returned.
static int sequence(uint32_t seed, bool ours, int *results) {
  static SMS_STS bus;
  static HardwareSerial serial;
  bus.pSerial = &serial;
  bus.IOTimeOut = 1;
  rng = seed;
  wire_reset();
  wire_servo = servo;
  if (ours) servo_bus_init();
  const int calls = rnd(1, 6);
  for (int k = 0; k < calls; ++k) {
    static const uint8_t ids[] = {1, 2, 3, 0xFE, 0, 7, 253};
    const uint8_t id = ids[rnd(0, sizeof ids - 1)], reg = (uint8_t)rnd(0, 255);
    const bool ack = rnd(0, 1);
    acks = rnd(0, 3) != 0;
    uint8_t data[64], got[64] = {0};
    const int n = rnd(1, 30);
    for (int i = 0; i < 64; ++i) data[i] = (uint8_t)rnd(0, 255);
    int r = 0;
    switch (rnd(0, 7)) {
    case 0:
      r = ours ? servo_read(id, reg, got, n) : bus.Read(id, reg, got, n);
      r = r * 1000 + got[0] + got[n - 1];
      break;
    case 1: r = ours ? servo_read_byte(id, reg) : bus.readByte(id, reg); break;
    case 2: r = ours ? servo_read_word(id, reg) : bus.readWord(id, reg); break;
    case 3:
      bus.Level = ack;
      r = ours ? servo_write(id, reg, data, n, ack) : bus.genWrite(id, reg, data, n);
      break;
    case 4:
      bus.Level = ack;
      r = ours ? servo_write_byte(id, reg, data[0], ack) : bus.writeByte(id, reg, data[0]);
      break;
    case 5:
      bus.Level = ack;
      r = ours ? servo_write_word(id, reg, data[0] | data[1] << 8, ack)
               : bus.writeWord(id, reg, data[0] | data[1] << 8);
      break;
    case 6: r = ours ? servo_ping(id) : bus.Ping(id); break;
    case 7: {
      uint8_t sids[3] = {1, 2, 3};
      const int count = rnd(1, 3), len = rnd(1, 7);
      if (ours) servo_sync_write(sids, count, reg, data, len);
      else bus.syncWrite(sids, count, reg, data, len);
      break;
    }
    }
    bus.Level = 1;
    results[k] = r;
  }
  return calls;
}

// How long a READ of a missing servo takes.
static double missing_ms(bool ours) {
  static SMS_STS bus;
  static HardwareSerial serial;
  bus.pSerial = &serial;
  bus.IOTimeOut = 1;
  wire_reset();
  wire_servo = nullptr;
  uint8_t b[15];
  const uint64_t t = wire_now();
  if (ours) servo_read(1, 56, b, 15);
  else bus.Read(1, 56, b, 15);
  return (wire_now() - t) / 151200.0;
}

int main(int argc, char **argv) {
  const int sequences = argc > 1 ? atoi(argv[1]) : 100000;
  static uint8_t sent[1 << 16];
  int fails = 0, calls = 0;
  servo_bus_init();
  if (!wire_init_ok()) ++fails;
  for (int s = 1; s <= sequences && fails < 10; ++s) {
    int theirs[8], mine[8];
    const int n = sequence(s, false, theirs);
    const int n_sent = wire_nsent;
    memcpy(sent, wire_sent, n_sent);
    sequence(s, true, mine);
    calls += n;
    const bool same_bytes = n_sent == wire_nsent && !memcmp(sent, wire_sent, n_sent);
    if (!same_bytes || memcmp(theirs, mine, n * sizeof mine[0])) {
      printf("FAIL  sequence %d: %s;", s, same_bytes ? "same bytes sent" : "different bytes sent");
      for (int k = 0; k < n; ++k) printf(" %d/%d", mine[k], theirs[k]);
      printf(" (ours/SCServo)\n");
      if (getenv("DUMP")) {
        for (int i = 0; i < n_sent; ++i) printf("%02X ", sent[i]);
        printf("\n");
        for (int i = 0; i < wire_nsent; ++i) printf("%02X ", wire_sent[i]);
        printf("\n");
      }
      ++fails;
    }
  }
  if (wire_errors) printf("FAIL  %d bytes sent without TXDIR\n", wire_errors), ++fails;
  printf("%s  %d sequences, %d calls: the same bytes and results as SCServo; a READ of a missing servo "
         "takes %.2f ms (SCServo %.2f ms)\n",
         fails ? "FAIL" : "ok   ", sequences, calls, missing_ms(true), missing_ms(false));
  return fails != 0;
}
