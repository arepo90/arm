// Host test of src/eeprom.c against the Teensy core's cores/teensy4/eeprom.c, both compiled
// unchanged (fake/imxrt.h), each on its own copy of the flash, through a model of FlexSPI's IP
// commands and the NOR flash behind them. Random write and read sequences, with many full-sector
// rewrites, must give the same IP commands, the same flash contents and the same reads as the core
// (and as a plain array). The model also checks what the hardware needs: write enable before
// program and erase, programs inside one page, only bits from 1 to 0, nothing outside the EEPROM
// sectors, interrupts off throughout, and afterwards the AHB buffer reset and the data cache
// invalidated over what changed. While interrupts are off the flash can't be read (it is mapped
// PROT_NONE), as on the hardware while it is busy.
//
//   make -C test/eeprom [SEED=n OPS=n]

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "eeprom.h"
#include "imxrt.h"

// The core's (FLASH_BASEADDR = CORE + EE_OFFSET on the compiler's command line).
uint8_t eeprom_read_byte(const uint8_t *addr);
void eeprom_write_byte(uint8_t *addr, uint8_t value);
void eeprom_read_block(void *buf, const void *addr, uint32_t len);
void eeprom_write_block(const void *buf, void *addr, uint32_t len);

#define MINE 0x60000000u  // where src/eeprom.c reads the flash: the real address
#define CORE 0x50000000u  // the core's copy
#define EE_OFFSET 0x7C0000u
#define EE_BYTES (63 * 4096)

#define FAIL(...) (printf("FAIL: " __VA_ARGS__), putchar('\n'), exit(1))

// ---- Flash: one memfd, mapped read-only at both addresses, and read-write for the model --------
static uint8_t *flash[2];  // [0] mine, [1] core: the model's view of the EEPROM sectors
static int target;         // whose flash the IP commands go to

static void flash_map(void) {
  const int fd = memfd_create("flash", 0);
  if (fd < 0 || ftruncate(fd, 2 * EE_BYTES)) FAIL("memfd");
  uint8_t *rw = mmap(NULL, 2 * EE_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (rw == MAP_FAILED) FAIL("mmap");
  flash[0] = rw, flash[1] = rw + EE_BYTES;
  memset(rw, 0xFF, 2 * EE_BYTES);
  const uint32_t at[2] = {MINE + EE_OFFSET, CORE + EE_OFFSET};
  for (int i = 0; i < 2; ++i) {
    void *p = mmap((void *)(uintptr_t)at[i], EE_BYTES, PROT_READ, MAP_SHARED | MAP_FIXED_NOREPLACE, fd,
                   (off_t)i * EE_BYTES);
    if (p != (void *)(uintptr_t)at[i]) FAIL("can't map the flash at 0x%08X", at[i]);
  }
}

static void flash_protect(int prot) {
  mprotect((void *)(uintptr_t)(MINE + EE_OFFSET), EE_BYTES, prot);
  mprotect((void *)(uintptr_t)(CORE + EE_OFFSET), EE_BYTES, prot);
}

// ---- FlexSPI model ------------------------------------------------------------------------
// Registers are plain memory; each access first lets the model act on what the code wrote since
// the last one (a command triggered, the TX data written, a reset requested).
static IMXRT_REGISTER32_t regs;
static int irq_on = 1, wren, done, tx_wait, busy;
static int changed, purged;  // flash changed in this interrupts-off stretch / AHB buffer reset since
static uint32_t changed_lo, changed_hi;  // what changed (AHB addresses), and what the cache dropped
static uint32_t dropped_lo, dropped_hi;
static long erases[2], programs[2];

typedef struct {
  uint32_t lut[4], ipcr0, ipcr1, data;
} command_t;
static command_t log_[2][1 << 16];
static int logged[2];

static uint32_t lut(uint32_t opcode, uint32_t pads, uint32_t operand) {
  return FLEXSPI_LUT_INSTRUCTION(opcode, pads, operand);
}

static uint8_t *flash_at(uint32_t offset, uint32_t n) {
  if (offset < EE_OFFSET || offset + n > EE_OFFSET + EE_BYTES)
    FAIL("flash 0x%06X..+%u: outside the EEPROM sectors", offset, n);
  changed = 1, purged = 0;
  const uint32_t ahb = (target ? CORE : MINE) + offset;
  if (ahb < changed_lo) changed_lo = ahb;
  if (ahb + n > changed_hi) changed_hi = ahb + n;
  return flash[target] + offset - EE_OFFSET;
}

static void program(void) {
  const uint32_t offset = regs.offset0A0, n = regs.offset0A4 & 0xFFFF;
  if (!wren) FAIL("program without write enable");
  if ((offset & 255) + n > 256) FAIL("program across a page");
  uint8_t data[8];
  memcpy(data, (const void *)&regs.offset180, 8);  // TFDR0, TFDR1
  uint8_t *f = flash_at(offset, n);
  for (uint32_t i = 0; i < n; ++i) f[i] &= data[i];
  memcpy(&log_[target][logged[target] - 1].data, data, n);
  regs.offset180 = regs.offset184 = 0xDEADBEEF;
  wren = 0, busy = 1, done = 1, ++programs[target];
}

static void command(void) {
  const uint32_t *l = (const uint32_t *)&regs.offset2F0;  // LUT60..63: sequence 15
  if (irq_on) FAIL("IP command with interrupts on");
  if (regs.offset01C != FLEXSPI_LUTCR_UNLOCK) FAIL("LUT not unlocked");
  if ((regs.offset0A4 >> 16 & 15) != 15) FAIL("not sequence 15");
  if ((l[0] & 0xFF00) != lut(FLEXSPI_LUT_OPCODE_CMD_SDR, FLEXSPI_LUT_NUM_PADS_1, 0)) FAIL("not a command");
  if (logged[target] == 1 << 16) FAIL("log full");
  command_t *c = &log_[target][logged[target]++];
  *c = (command_t){{l[0], l[1], l[2], l[3]}, regs.offset0A0, regs.offset0A4, 0};
  const uint32_t addr24 = lut(FLEXSPI_LUT_OPCODE_RADDR_SDR, FLEXSPI_LUT_NUM_PADS_1, 24);
  done = 0;
  switch (l[0] & 0xFF) {
    case 0x06:  // write enable
      wren = done = 1;
      break;
    case 0x05:  // read status register
      if (l[0] >> 16 != lut(FLEXSPI_LUT_OPCODE_READ_SDR, FLEXSPI_LUT_NUM_PADS_1, 1)) FAIL("status read");
      regs.offset100 = busy ? 1 : 0;  // RFDR0
      if (busy) --busy;
      done = 1;
      break;
    case 0x32:  // quad page program: the data comes through the TX FIFO
      if (l[0] >> 16 != addr24 || l[1] != lut(FLEXSPI_LUT_OPCODE_WRITE_SDR, FLEXSPI_LUT_NUM_PADS_4, 1))
        FAIL("program sequence");
      tx_wait = 1;
      break;
    case 0x20:  // 4 KB sector erase
      if (l[0] >> 16 != addr24 || l[1]) FAIL("erase sequence");
      if (!wren) FAIL("erase without write enable");
      if (regs.offset0A0 & 0xFFF) FAIL("erase not on a sector");
      memset(flash_at(regs.offset0A0, 4096), 0xFF, 4096);
      wren = 0, busy = 3, done = 1, ++erases[target];
      break;
    default:
      FAIL("unknown flash command 0x%02X", l[0] & 0xFF);
  }
}

IMXRT_REGISTER32_t *sim_flexspi(void) {
  if (regs.offset000 & FLEXSPI_MCR0_SWRESET) regs.offset000 &= ~FLEXSPI_MCR0_SWRESET, purged = 1;
  // The program's data: the INTR read that showed IPTXWE, the TFDR write, the IPTXWE write.
  if (tx_wait && ++tx_wait == 3) tx_wait = 0, program();
  if (regs.offset0B0 & FLEXSPI_IPCMD_TRG) regs.offset0B0 = 0, command();
  regs.offset014 = (done ? FLEXSPI_INTR_IPCMDDONE : 0) | (tx_wait ? FLEXSPI_INTR_IPTXWE : 0);
  return &regs;
}

void arm_dcache_delete(void *addr, uint32_t size) {
  const uint32_t a = (uint32_t)(uintptr_t)addr & ~31u, end = (uint32_t)(uintptr_t)addr + size;
  if (a < dropped_lo) dropped_lo = a;
  if (end > dropped_hi) dropped_hi = end;
}

void sim_irq(int on) {
  if (on && !irq_on) {
    if (changed && !purged) FAIL("flash changed, no AHB buffer reset after");
    if (changed && (dropped_lo > changed_lo || dropped_hi < changed_hi))
      FAIL("cache dropped 0x%08X..0x%08X, flash changed 0x%08X..0x%08X", dropped_lo, dropped_hi, changed_lo,
           changed_hi);
    if (busy || tx_wait) FAIL("interrupts on with the flash busy");
  }
  if (!on) changed = 0, changed_lo = dropped_lo = ~0u, changed_hi = dropped_hi = 0;
  irq_on = on;
  flash_protect(on ? PROT_READ : PROT_NONE);
}

// ---- Test -----------------------------------------------------------------------------------
static uint8_t model[EEPROM_SIZE];

static void same_commands(const char *what) {
  if (logged[0] != logged[1] || memcmp(log_[0], log_[1], logged[0] * sizeof(command_t)))
    FAIL("%s: different IP commands (%d mine, %d core)", what, logged[0], logged[1]);
  logged[0] = logged[1] = 0;
}

static void same_flash(void) {
  if (memcmp(flash[0], flash[1], EE_BYTES)) FAIL("different flash contents");
}

static void same_reads(void) {
  static uint8_t a[EEPROM_SIZE + 8], b[EEPROM_SIZE + 8];
  eeprom_read(0, a, sizeof a);
  target = 1;
  eeprom_read_block(b, 0, EEPROM_SIZE);
  for (int i = EEPROM_SIZE; i < (int)sizeof b; ++i) b[i] = eeprom_read_byte((const uint8_t *)(uintptr_t)i);
  if (memcmp(a, b, sizeof a)) FAIL("different reads");
  if (memcmp(a, model, EEPROM_SIZE)) FAIL("reads differ from what was written");
}

static uint32_t rnd(uint32_t n) { return (uint32_t)random() % n; }

static uint8_t rnd_byte(void) { return rnd(8) ? (uint8_t)random() : 0xFF; }

// Writes n bytes at addr (bytes past the end are ignored by both) with both, and the model.
static void write_both(uint32_t addr, const uint8_t *d, uint32_t n) {
  target = 0;
  eeprom_write(addr, d, n);
  target = 1;
  if (n == 1) eeprom_write_byte((uint8_t *)(uintptr_t)addr, d[0]);  // EEPROM.write
  else eeprom_write_block(d, (void *)(uintptr_t)addr, n);           // EEPROM.put
  for (uint32_t i = 0; i < n; ++i) {
    if (addr + i < EEPROM_SIZE) model[addr + i] = d[i];
  }
  same_commands("write");
}

int main(int argc, char **argv) {
  const unsigned seed = argc > 1 ? (unsigned)atoi(argv[1]) : 1;
  const long ops = argc > 2 ? atol(argv[2]) : 40000;
  srandom(seed);
  flash_map();
  memset(model, 0xFF, sizeof model);

  // The Arduino build's history: the core alone writes, then src/eeprom.c starts on that flash.
  target = 1;
  for (int i = 0; i < 9000; ++i) {
    const uint32_t a = i % 3 ? 7 + 252 * rnd(4) : rnd(EEPROM_SIZE);  // two thirds to one sector
    model[a] = rnd_byte();
    eeprom_write_byte((uint8_t *)(uintptr_t)a, model[a]);
    logged[1] = 0;
  }
  memcpy(flash[0], flash[1], EE_BYTES);
  logged[1] = 0;
  same_reads();
  const long history = erases[1];

  uint8_t buf[700];
  for (long op = 0; op < ops; ++op) {
    const uint32_t kind = rnd(100);
    if (kind < 60) {  // one byte: mostly a few addresses of the same two sectors (full rewrites)
      const uint32_t a = kind < 45 ? 3 + 252 * rnd(5) + 4 * rnd(2) : rnd(EEPROM_SIZE + 20);
      buf[0] = rnd_byte();
      write_both(a, buf, 1);
    } else if (kind < 90) {  // a settings record: what is there, a few bytes changed
      const uint32_t a = rnd(4) ? 0 : rnd(EEPROM_SIZE + 20), n = 1 + rnd(sizeof buf);
      for (uint32_t i = 0; i < n; ++i) buf[i] = a + i < EEPROM_SIZE ? model[a + i] : 0;
      for (uint32_t k = rnd(12); k; --k) buf[rnd(n)] = rnd_byte();
      write_both(a, buf, n);
    } else {  // read some bytes with both
      const uint32_t a = rnd(EEPROM_SIZE + 20), n = 1 + rnd(64);
      uint8_t x[64], y[64];
      target = 0;
      eeprom_read(a, x, n);
      for (uint32_t i = 0; i < n; ++i) {
        y[i] = eeprom_read_byte((const uint8_t *)(uintptr_t)(a + i));
        if (x[i] != y[i] || x[i] != (a + i < EEPROM_SIZE ? model[a + i] : 0xFF)) FAIL("read at %u", a + i);
      }
    }
    if (op % 1000 == 0) same_flash(), same_reads();
  }
  same_flash();
  same_reads();
  printf("eeprom: %ld ops, seed %u: the same IP commands, flash and reads as the core (each: %ld records "
         "programmed, %ld sector rewrites; and %ld rewrites by the core before)\n",
         ops, seed, programs[0], erases[0], history);
  return 0;
}
