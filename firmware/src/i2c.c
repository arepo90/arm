// I2C master on LPI2C1 and LPI2C4, as the Teensy's Wire library (libraries/Wire/WireIMXRT.cpp):
// the same clock, timings and pads, and endTransmission()'s and requestFrom()'s results and timeouts.
// Polled: the transmit FIFO takes 4 commands, each a START + address, a data byte, a read of n bytes,
// or a STOP.

#include "i2c.h"

#include "board.h"

typedef struct {
  IMXRT_LPI2C_t *port;
  volatile uint32_t *gate;  // its clock gate register, and the bits that turn it on
  uint32_t gate_on;
  volatile uint32_t *scl_mux, *sda_mux, *scl_pad, *sda_pad, *scl_select, *sda_select;
  uint32_t mux;               // the pins' LPI2C function (ALT)
  uint32_t scl_bit, sda_bit;  // as GPIO6 pins, to clock a stuck bus free
} bus_t;

static const bus_t buses[2] = {
    {  // bus 1: pin 19 SCL = GPIO_AD_B1_00, pin 18 SDA = GPIO_AD_B1_01
     .port = &IMXRT_LPI2C1, .gate = &CCM_CCGR2, .gate_on = CCM_CCGR2_LPI2C1(CCM_CCGR_ON),
     .scl_mux = &IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_00, .sda_mux = &IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_01,
     .scl_pad = &IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_00, .sda_pad = &IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_01,
     .scl_select = &IOMUXC_LPI2C1_SCL_SELECT_INPUT, .sda_select = &IOMUXC_LPI2C1_SDA_SELECT_INPUT,
     .mux = 3, .scl_bit = 1 << 16, .sda_bit = 1 << 17},
    {  // bus 4: pin 24 SCL = GPIO_AD_B0_12, pin 25 SDA = GPIO_AD_B0_13
     .port = &IMXRT_LPI2C4, .gate = &CCM_CCGR6, .gate_on = CCM_CCGR6_LPI2C4_SERIAL(CCM_CCGR_ON),
     .scl_mux = &IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_12, .sda_mux = &IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_13,
     .scl_pad = &IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_12, .sda_pad = &IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_13,
     .scl_select = &IOMUXC_LPI2C4_SCL_SELECT_INPUT, .sda_select = &IOMUXC_LPI2C4_SDA_SELECT_INPUT,
     .mux = 0, .scl_bit = 1 << 12, .sda_bit = 1 << 13},
};

#define SION 0x10  // the pad's input stays on: the module sees the line itself (stretching, arbitration)
// Open drain, 22 kOhm pull-up, hysteresis, medium drive (DSE 4), fast slew, 100 MHz speed.
#define PAD (IOMUXC_PAD_ODE | IOMUXC_PAD_SRE | IOMUXC_PAD_DSE(4) | IOMUXC_PAD_SPEED(1) | IOMUXC_PAD_PKE | \
             IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3) | IOMUXC_PAD_HYS)
#define MSR_FLAGS 0x7F00  // MSR's write-1-to-clear flags (end of packet, STOP, NACK, arbitration, ...)
#define TIMEOUT_MS 50

static const bus_t *bus_of(int bus) { return &buses[bus == I2C_BUS4]; }

void i2c_init(int bus, uint32_t hz) {
  const bus_t *b = bus_of(bus);
  IMXRT_LPI2C_t *p = b->port;
  // LPI2C clock root: the 24 MHz crystal, / 1.
  CCM_CSCDR2 = (CCM_CSCDR2 & ~CCM_CSCDR2_LPI2C_CLK_PODF(63)) | CCM_CSCDR2_LPI2C_CLK_SEL;
  *b->gate |= b->gate_on;
  p->MCR = LPI2C_MCR_RST;
  p->MCR = 0;
  // SCL low and high times in prescaled clocks (+1 each, plus the SCL rise and filter latency); SDA
  // valid and the START/STOP hold times; glitch filters; the bus counts as idle after BUSIDLE clocks
  // of both lines high; PINLOW: a device holding SCL low for 15 ms ends the transfer (PLTF).
  if (hz < 400000) {  // 12 MHz: 60 + 56 clocks + latency = 100 kHz
    p->MCCR0 = LPI2C_MCCR0_CLKHI(55) | LPI2C_MCCR0_CLKLO(59) | LPI2C_MCCR0_DATAVD(25) | LPI2C_MCCR0_SETHOLD(40);
    p->MCFGR1 = LPI2C_MCFGR1_PRESCALE(1);
    p->MCFGR2 = LPI2C_MCFGR2_FILTSDA(5) | LPI2C_MCFGR2_FILTSCL(5) | LPI2C_MCFGR2_BUSIDLE(3000);  // 250 us
    p->MCFGR3 = LPI2C_MCFGR3_PINLOW(15000 * 12 / 256 + 1);
  } else if (hz < 1000000) {  // 24 MHz: 29 + 27 clocks + latency = 400 kHz
    p->MCCR0 = LPI2C_MCCR0_CLKHI(26) | LPI2C_MCCR0_CLKLO(28) | LPI2C_MCCR0_DATAVD(12) | LPI2C_MCCR0_SETHOLD(18);
    p->MCFGR1 = LPI2C_MCFGR1_PRESCALE(0);
    p->MCFGR2 = LPI2C_MCFGR2_FILTSDA(2) | LPI2C_MCFGR2_FILTSCL(2) | LPI2C_MCFGR2_BUSIDLE(3600);  // 150 us
    p->MCFGR3 = LPI2C_MCFGR3_PINLOW(15000 * 24 / 256 + 1);
  } else {  // 24 MHz: 11 + 10 clocks + latency = 1 MHz
    p->MCCR0 = LPI2C_MCCR0_CLKHI(9) | LPI2C_MCCR0_CLKLO(10) | LPI2C_MCCR0_DATAVD(4) | LPI2C_MCCR0_SETHOLD(7);
    p->MCFGR1 = LPI2C_MCFGR1_PRESCALE(0);
    p->MCFGR2 = LPI2C_MCFGR2_FILTSDA(1) | LPI2C_MCFGR2_FILTSCL(1) | LPI2C_MCFGR2_BUSIDLE(2400);  // 100 us
    p->MCFGR3 = LPI2C_MCFGR3_PINLOW(15000 * 24 / 256 + 1);
  }
  p->MCCR1 = p->MCCR0;  // (high-speed mode: unused)
  p->MCFGR0 = 0;
  p->MFCR = LPI2C_MFCR_RXWATER(1) | LPI2C_MFCR_TXWATER(1);
  p->MCR = LPI2C_MCR_MEN;

  *b->scl_pad = PAD;
  *b->sda_pad = PAD;
  *b->scl_mux = b->mux | SION;
  *b->sda_mux = b->mux | SION;
  *b->scl_select = 1;  // the module's inputs come from these pads (each can come from two)
  *b->sda_select = 1;
}

// A device stopped mid-byte holds SDA low: up to 9 clocks by hand (GPIO) let it finish. True if both
// lines are then high.
static bool unstick(const bus_t *b) {
  bool ok = false;
  *b->sda_mux = 5 | SION;  // ALT5: GPIO (open drain from the pad setting; high = released)
  GPIO6_DR_SET = b->sda_bit;
  GPIO6_GDIR |= b->sda_bit;
  *b->scl_mux = 5 | SION;
  GPIO6_DR_SET = b->scl_bit;
  GPIO6_GDIR |= b->scl_bit;
  delay_us(10);
  for (int i = 0; i < 9; ++i) {
    if ((GPIO6_PSR & b->sda_bit) && (GPIO6_PSR & b->scl_bit)) {
      ok = true;
      break;
    }
    GPIO6_DR_CLEAR = b->scl_bit;
    delay_us(5);
    GPIO6_DR_SET = b->scl_bit;
    delay_us(5);
  }
  *b->sda_mux = b->mux | SION;
  *b->scl_mux = b->mux | SION;
  return ok;
}

// Until the bus is free, or already ours (after a write without STOP); unsticks it after 16 ms.
static bool wait_idle(const bus_t *b) {
  const uint32_t start = millis();
  for (;;) {
    const uint32_t s = b->port->MSR;
    if (!(s & LPI2C_MSR_BBF) || (s & LPI2C_MSR_MBF)) break;
    if (millis() - start > 16) {
      if (unstick(b)) break;
      return false;
    }
  }
  b->port->MSR = MSR_FLAGS;
  return true;
}

// Ends a failed transfer: drops what is queued, and (stop) asks for a STOP.
static void abort_transfer(IMXRT_LPI2C_t *p, bool stop) {
  p->MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
  if (stop) p->MTDR = LPI2C_MTDR_CMD_STOP;
}

int i2c_write(int bus, uint8_t addr, const uint8_t *data, int n, bool stop) {
  const bus_t *b = bus_of(bus);
  IMXRT_LPI2C_t *p = b->port;
  if (n > 136) return I2C_TOO_LONG;  // Wire's buffer
  if (!wait_idle(b)) return I2C_OTHER;
  int i = -1;  // next to queue: -1 START + address, 0..n-1 the data, n the STOP; n + 1: all queued
  const uint32_t start = millis();
  for (;;) {
    for (uint32_t queued = p->MFSR & 7; i <= n && queued < 4; ++queued, ++i) {
      if (i < 0) p->MTDR = LPI2C_MTDR_CMD_START | (addr & 0x7F) << 1;
      else if (i < n) p->MTDR = LPI2C_MTDR_CMD_TRANSMIT | data[i];
      else if (stop) p->MTDR = LPI2C_MTDR_CMD_STOP;
    }
    const uint32_t s = p->MSR;
    if (s & (LPI2C_MSR_ALF | LPI2C_MSR_FEF)) {  // arbitration lost (Wire: 4), FIFO error (Wire: 5)
      abort_transfer(p, false);
      return I2C_OTHER;
    }
    if (s & LPI2C_MSR_NDF) {  // NACK, of the address or a data byte: Wire tells them apart no more
      abort_transfer(p, true);
      return I2C_ADDR_NACK;
    }
    if ((s & LPI2C_MSR_PLTF) || millis() - start > TIMEOUT_MS) {
      abort_transfer(p, true);
      return I2C_OTHER;
    }
    if (i > n && !(p->MFSR & 7) && ((s & LPI2C_MSR_SDF) || !stop)) return I2C_OK;
  }
}

int i2c_read(int bus, uint8_t addr, uint8_t *data, int n) {
  const bus_t *b = bus_of(bus);
  IMXRT_LPI2C_t *p = b->port;
  if (n < 1 || n > 256) return 0;
  if (!wait_idle(b)) return 0;
  p->MTDR = LPI2C_MTDR_CMD_START | (addr & 0x7F) << 1 | 1;
  p->MTDR = LPI2C_MTDR_CMD_RECEIVE | (n - 1);
  p->MTDR = LPI2C_MTDR_CMD_STOP;
  int got = 0;
  const uint32_t start = millis();
  for (;;) {
    while (got < n && (p->MFSR >> 16 & 7)) data[got++] = (uint8_t)p->MRDR;
    const uint32_t s = p->MSR;
    if (s & LPI2C_MSR_ALF) {
      abort_transfer(p, false);
      break;
    }
    if ((s & (LPI2C_MSR_NDF | LPI2C_MSR_PLTF)) || millis() - start > TIMEOUT_MS) {
      abort_transfer(p, true);
      break;
    }
    if (got == n && !(p->MFSR & 7) && (s & LPI2C_MSR_SDF)) break;
  }
  if (p->MFSR >> 16 & 7) p->MCR |= LPI2C_MCR_RRF;
  return got;
}
