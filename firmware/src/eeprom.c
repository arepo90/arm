// The EEPROM emulation of the Teensy core's eeprom.c (Teensy 4.1), byte for byte the same flash
// contents, so settings saved by the Arduino build read back here and the other way round.
//
// 63 flash sectors of 4 KB at the top of the 8 MB flash, below the last 4 KB. Each sector is a log of
// 16-bit records, key | value << 8, appended at its first erased (0xFFFF) slot; byte a is kept in
// sector (a / 4) % 63 under key a % 4 + 4 * (a / 4 / 63), and the last record with its key wins (no
// record: 0xFF). A full sector (2048 records) is erased and rewritten with one record per byte that
// isn't 0xFF.
//
// The flash is programmed with FlexSPI IP commands, with interrupts off until it is ready again:
// meanwhile nothing may read the flash, so this code runs from ITCM (as all .text).

#include <stdbool.h>
#include <string.h>

#include "eeprom.h"
#include "imxrt.h"

#define FLASH_BASE 0x607C0000u  // where the first sector reads (flash offset 0x7C0000)
#define SECTORS 63
#define RECORDS 2048  // per sector

static uint16_t used[SECTORS];  // records in each sector
static bool scanned;

static const uint16_t *sector(uint32_t s) { return (const uint16_t *)(FLASH_BASE + s * 4096); }

static void scan(void) {
  for (uint32_t s = 0; s < SECTORS; ++s) {
    uint32_t n = 0;
    while (n < RECORDS && sector(s)[n] != 0xFFFF) ++n;
    used[s] = n;
  }
  scanned = true;
}

// ---- Flash: FlexSPI IP commands, in LUT sequence 15 (sequence 0 is the boot ROM's quad read) ----
#define LUT(op, pads, operand) \
  FLEXSPI_LUT_INSTRUCTION(FLEXSPI_LUT_OPCODE_##op, FLEXSPI_LUT_NUM_PADS_##pads, operand)
#define CMD(c) LUT(CMD_SDR, 1, c)           // a command byte, one data line
#define ADDR24 (LUT(RADDR_SDR, 1, 24) << 16)  // then 24 address bits, one line

static void ip_command(uint32_t lut0, uint32_t lut1, uint32_t addr, uint32_t size) {
  FLEXSPI_LUT60 = lut0;
  FLEXSPI_LUT61 = lut1;
  FLEXSPI_LUT62 = 0;
  FLEXSPI_LUT63 = 0;
  FLEXSPI_IPCR0 = addr & 0x00FFFFFF;
  FLEXSPI_IPCR1 = FLEXSPI_IPCR1_ISEQID(15) | FLEXSPI_IPCR1_IDATSZ(size);
  FLEXSPI_IPCMD = FLEXSPI_IPCMD_TRG;
}

static void ip_done(void) {
  while (!(FLEXSPI_INTR & FLEXSPI_INTR_IPCMDDONE)) {
  }
  FLEXSPI_INTR = FLEXSPI_INTR_IPCMDDONE;
}

static void write_enable(void) {
  FLEXSPI_LUTKEY = FLEXSPI_LUTKEY_VALUE;
  FLEXSPI_LUTCR = FLEXSPI_LUTCR_UNLOCK;
  ip_command(CMD(0x06), 0, 0, 0);
  ip_done();
}

// Waits until the flash has finished (status register bit 0, write in progress), drops what
// FlexSPI's AHB read buffer holds of the old contents and what the data cache holds of addr..+n,
// and turns interrupts back on.
static void finish(uint32_t addr, uint32_t n) {
  uint8_t status;
  do {
    FLEXSPI_IPRXFCR = FLEXSPI_IPRXFCR_CLRIPRXF;
    ip_command(CMD(0x05) | LUT(READ_SDR, 1, 1) << 16, 0, 0, 1);  // read status register
    ip_done();
    status = *(volatile uint8_t *)&FLEXSPI_RFDR0;
  } while (status & 1);
  FLEXSPI_MCR0 |= FLEXSPI_MCR0_SWRESET;
  while (FLEXSPI_MCR0 & FLEXSPI_MCR0_SWRESET) {
  }
  arm_dcache_delete((void *)addr, n);
  __enable_irq();
}

static bool in_eeprom(uint32_t addr, uint32_t n) {
  return addr >= FLASH_BASE && addr + n <= FLASH_BASE + SECTORS * 4096;
}

// Programs one record into erased flash.
static void flash_program(const uint16_t *at, uint16_t record) {
  const uint32_t addr = (uint32_t)at;
  if (!in_eeprom(addr, 2)) return;
  __disable_irq();
  write_enable();
  FLEXSPI_IPTXFCR = FLEXSPI_IPTXFCR_CLRIPTXF;
  ip_command(CMD(0x32) | ADDR24, LUT(WRITE_SDR, 4, 1), addr, 2);  // quad page program, 2 bytes
  while (!(FLEXSPI_INTR & FLEXSPI_INTR_IPTXWE)) {
  }
  FLEXSPI_TFDR0 = 0xFFFF0000 | record;
  FLEXSPI_INTR = FLEXSPI_INTR_IPTXWE;  // hands the FIFO the data
  ip_done();
  FLEXSPI_INTR = FLEXSPI_INTR_IPTXWE;
  finish(addr, 2);
}

static void flash_erase(const uint16_t *at) {
  const uint32_t addr = (uint32_t)at;
  if (!in_eeprom(addr, 4096) || (addr & 0xFFF)) return;
  __disable_irq();
  write_enable();
  ip_command(CMD(0x20) | ADDR24, 0, addr, 0);  // 4 KB sector erase
  ip_done();
  finish(addr, 4096);
}

// ---- Bytes ---------------------------------------------------------------------------
#define SECTOR(addr) (((addr) >> 2) % SECTORS)
#define KEY(addr) (((addr) & 3) | ((addr) >> 2) / SECTORS << 2)

static uint8_t read_byte(uint32_t addr) {
  const uint16_t *p = sector(SECTOR(addr));
  uint8_t v = 0xFF;
  for (uint32_t i = 0; i < used[SECTOR(addr)]; ++i) {
    if ((p[i] & 255) == KEY(addr)) v = p[i] >> 8;
  }
  return v;
}

static void write_byte(uint32_t addr, uint8_t v) {
  if (read_byte(addr) == v) return;
  const uint32_t s = SECTOR(addr);
  const uint16_t *p = sector(s);
  if (used[s] < RECORDS) {
    flash_program(&p[used[s]], KEY(addr) | v << 8);
    ++used[s];
    return;
  }
  uint8_t latest[256];
  memset(latest, 0xFF, sizeof latest);
  for (uint32_t i = 0; i < RECORDS; ++i) latest[p[i] & 255] = p[i] >> 8;
  latest[KEY(addr)] = v;
  flash_erase(p);
  uint32_t n = 0;
  for (uint32_t k = 0; k < 256; ++k) {
    if (latest[k] != 0xFF) flash_program(&p[n++], k | latest[k] << 8);
  }
  used[s] = n;
}

void eeprom_read(uint32_t addr, void *data, uint32_t n) {
  uint8_t *d = data;
  if (!scanned) scan();
  for (uint32_t i = 0; i < n; ++i) d[i] = addr + i < EEPROM_SIZE ? read_byte(addr + i) : 0xFF;
}

void eeprom_write(uint32_t addr, const void *data, uint32_t n) {
  const uint8_t *d = data;
  if (!scanned) scan();
  for (uint32_t i = 0; i < n; ++i) {
    if (addr + i < EEPROM_SIZE) write_byte(addr + i, d[i]);
  }
}
