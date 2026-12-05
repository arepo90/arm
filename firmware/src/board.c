// Time (SysTick + cycle counter), the control timer (PIT), the watchdog (WDOG3), the LED, reboots.

#include "board.h"

#include <stdio.h>

// ---- Time: millis() from SysTick, micros() interpolated with the cycle counter ----
static volatile uint32_t tick_ms, tick_cycles;

bool usb_configured(void);
void fault_record(const uint32_t *frame) __attribute__((noreturn));

// r0 = the interrupted code's exception frame, for the DEV check below.
__attribute__((naked)) void systick_isr(void) { __asm__ volatile("mov r0, sp\n b systick_tick\n"); }

__attribute__((used)) void systick_tick(const uint32_t *frame) {
  tick_cycles = ARM_DWT_CYCCNT;
  tick_ms = tick_ms + 1;
  // DEV builds: no USB 5 s after reset means a broken build: record where it was (crash_report(),
  // exception 15) and let it be reflashed.
  if (DEV && tick_ms == 5000 && !usb_configured()) fault_record(frame);
}

uint32_t millis(void) { return tick_ms; }

uint32_t micros(void) {
  uint32_t ms, at;
  do {
    ms = tick_ms;
    at = tick_cycles;
  } while (ms != tick_ms);
  const uint32_t elapsed = ARM_DWT_CYCCNT - at;
  // cycles -> us: x 2^32 / (F_CPU / 1e6), then >> 32. At most one tick ahead of the last SysTick
  // (it can be held off by a higher-priority interrupt).
  uint32_t us = (uint32_t)(((uint64_t)elapsed * (uint32_t)(4294967296.0 * 1e6 / F_CPU)) >> 32);
  if (us > 1000) us = 1000;
  return ms * 1000 + us;
}

void delay_us(uint32_t us) {
  const uint32_t start = cycles(), n = us * (F_CPU / 1000000);
  while (cycles() - start < n) {
  }
}

void delay_ms(uint32_t ms) {
  while (ms--) delay_us(1000);
}

// ---- Control timer: PIT channel 0, 24 MHz -----------------------------------------
static void (*control_fn)(void);

void pit_isr(void) {
  if (PIT_TFLG0) {
    PIT_TFLG0 = 1;
    control_fn();
  }
}

void control_timer_start(void (*fn)(void), uint32_t period_us) {
  control_fn = fn;
  CCM_CCGR1 |= CCM_CCGR1_PIT(CCM_CCGR_ON);
  PIT_MCR = PIT_MCR_FRZ;  // module on; stops in debug halt
  PIT_TCTRL0 = PIT_TCTRL1 = PIT_TCTRL2 = PIT_TCTRL3 = 0;  // the boot ROM may have used them; one interrupt for all
  PIT_LDVAL0 = period_us * (F_OSC / 1000000) - 1;
  PIT_TFLG0 = 1;
  PIT_TCTRL0 = PIT_TCTRL_TIE | PIT_TCTRL_TEN;
  NVIC_SET_PRIORITY(IRQ_PIT, PRIO_CONTROL);
  NVIC_ENABLE_IRQ(IRQ_PIT);
}

void control_timer_period(uint32_t period_us) { PIT_LDVAL0 = period_us * (F_OSC / 1000000) - 1; }

// ---- Watchdog: RTWDOG (WDOG3) on the 32 kHz clock -----------------------------------
static bool watchdog_on;

bool watchdog_start(uint32_t ms) {
  uint32_t count = 32768 * ms / 1000;
  if (count > 0xFFFF) count = 0xFFFF;  // a 16-bit count of the 32 kHz clock: 2 s at most
  CCM_CCGR5 |= CCM_CCGR5_WDOG3(CCM_CCGR_ON);
  irq_disable();
  WDOG3_CNT = 0xD928C520;  // unlock: then about 255 bus clocks to reconfigure
  uint32_t spins = 0;
  while (!(WDOG3_CS & WDOG_CS_ULK) && ++spins < 100000) {
  }
  if (WDOG3_CS & WDOG_CS_ULK) {
    WDOG3_WIN = 0;
    WDOG3_TOVAL = count;
    WDOG3_CS = WDOG_CS_CMD32EN | WDOG_CS_CLK(1) | WDOG_CS_EN | WDOG_CS_UPDATE;
    watchdog_on = true;
  }
  spins = 0;  // feeding before the new settings are in force could disturb them: interrupts stay off
  while (watchdog_on && !(WDOG3_CS & WDOG_CS_RCS) && ++spins < 100000) {
  }
  irq_enable();
  return watchdog_on;
}

void watchdog_feed(void) {
  if (watchdog_on) WDOG3_CNT = 0xB480A602;
}

// ---- LED: pin 13 = GPIO_B0_03, fast GPIO7 bit 3 ---------------------------------------
void led_init(void) {
  IOMUXC_SW_PAD_CTL_PAD_GPIO_B0_03 = IOMUXC_PAD_DSE(7);
  IOMUXC_SW_MUX_CTL_PAD_GPIO_B0_03 = 5;  // ALT5: GPIO
  GPIO7_GDIR |= 1 << 3;
}

void led_set(bool on) {
  if (on) GPIO7_DR_SET = 1 << 3;
  else GPIO7_DR_CLEAR = 1 << 3;
}

// ---- Reboots ---------------------------------------------------------------------------
void reboot(void) {
  irq_disable();
  SCB_AIRCR = 0x05FA0004;  // SYSRESETREQ
  for (;;) {
  }
}

// SRC_SRSR keeps a bit for each kind of reset until it is cleared (writing 1): read once and cleared,
// so the next boot shows only its own. A brown-out and an upload read as power-on (an upload: seen on
// the hand, 2026-11-27).
const char *reset_cause(void) {
  static char text[200];
  if (text[0]) return text;
  const uint32_t srsr = SRC_SRSR;
  SRC_SRSR = srsr;
  static const struct {
    uint32_t bit;
    const char *name;
  } CAUSES[] = {
      {SRC_SRSR_WDOG3_RST_B, "watchdog (WDOG3: the firmware hung)"},
      {SRC_SRSR_WDOG_RST_B, "watchdog 1"},
      {SRC_SRSR_TEMPSENSE_RST_B, "chip temperature"},
      {SRC_SRSR_LOCKUP_SYSRESETREQ, "software (a reboot, or after a fault)"},
      {SRC_SRSR_JTAG_SW_RST, "debug port, software"},
      {SRC_SRSR_JTAG_RST_B, "debug port"},
      {SRC_SRSR_IPP_USER_RESET_B, "reset pin"},
      {SRC_SRSR_CSU_RESET_B, "security (CSU)"},
      {SRC_SRSR_IPP_RESET_B, "power-on, brown-out or an upload"},
  };
  int n = 0;
  for (unsigned i = 0; i < sizeof CAUSES / sizeof *CAUSES && n < (int)sizeof text - 40; ++i) {
    if (srsr & CAUSES[i].bit) n += snprintf(text + n, sizeof text - n, "%s%s", n ? ", " : "", CAUSES[i].name);
  }
  snprintf(text + n, sizeof text - n, "%s(SRC_SRSR 0x%03lX)", n ? " " : "unknown ", (unsigned long)srsr);
  return text;
}

// What must happen before the bootloader takes over (it may wait there for an upload for good): the
// application defines it to stop the motors (main.c: zero duty).
__attribute__((weak)) void on_bootloader(void) {}

// The Teensy's bootloader chip watches the debug port: this breakpoint hands it the processor.
// (A Teensy locked in secure mode would need the ROM's reboot instead; this one isn't.)
void reboot_bootloader(void) {
  irq_disable();
  on_bootloader();
  __asm__ volatile("bkpt #251");
  for (;;) {
  }
}
