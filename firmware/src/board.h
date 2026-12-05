// The Teensy 4.1 itself: time, the control timer, the watchdog, the LED, interrupt priorities,
// the lock that holds off the control interrupt, reboots. startup.c and board.c.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "imxrt.h"

// 150 MHz requested, as the Arduino build (board_build.f_cpu): the ARM PLL's nearest is 756 / 5.
#define F_CPU 151200000u
#define F_BUS (F_CPU / 2)  // IPG clock
// What the peripheral clock roots run from (startup.c): the 24 MHz crystal.
#define F_OSC 24000000u

// NVIC priorities (0 highest; the i.MX RT1062 has 16 levels, in steps of 16). The control
// interrupt sits below everything else, so loop() code can mask only it (control_lock()). The
// interrupts above it must stay short (tens of us): the control interrupt polls the servo bus,
// whose receive FIFO holds 4 bytes (40 us at 1 Mbps).
#define PRIO_SYSTICK 32
#define PRIO_USB 128
#define PRIO_DMA 128
#define PRIO_CONTROL 160

// DEV=1 (make DEV=1): a fault, or USB not configured 5 s after power-up, enters the bootloader
// instead of resetting, so a broken build can always be reflashed without the button.
#ifndef DEV
#define DEV 0
#endif

#define DMAMEM __attribute__((section(".dmabuffers"), used))  // OCRAM: for big DMA buffers
#define FLASHMEM __attribute__((section(".flashmem")))        // runs from flash (rarely-used code)

// ---- Time --------------------------------------------------------------------
uint32_t millis(void);  // since reset; wraps after 49 days
uint32_t micros(void);  // since reset; wraps after 71 minutes, in step with millis()
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
static inline uint32_t cycles(void) { return ARM_DWT_CYCCNT; }  // CPU cycles, F_CPU per second

// ---- Interrupts --------------------------------------------------------------
static inline void irq_disable(void) { __asm__ volatile("cpsid i" ::: "memory"); }
static inline void irq_enable(void) { __asm__ volatile("cpsie i" ::: "memory"); }

static inline uint32_t basepri_get(void) {
  uint32_t v;
  __asm__ volatile("mrs %0, basepri" : "=r"(v));
  return v;
}

// With interrupts briefly off, so a raised mask is in force on the next instruction (Cortex-M7).
static inline void basepri_set(uint32_t v) {
  uint32_t primask;
  __asm__ volatile("mrs %0, primask" : "=r"(primask));
  __asm__ volatile("cpsid i" ::: "memory");
  __asm__ volatile("msr basepri, %0" ::"r"(v) : "memory");
  __asm__ volatile("isb" ::: "memory");
  if (!primask) __asm__ volatile("cpsie i" ::: "memory");
}

// While locked, the control interrupt waits (and runs as soon as it is unlocked); everything above
// it keeps running. Nestable: pass control_unlock() what control_lock() returned.
static inline uint32_t control_lock(void) {
  const uint32_t saved = basepri_get();
  if (!saved || saved > PRIO_CONTROL) basepri_set(PRIO_CONTROL);
  return saved;
}
static inline void control_unlock(uint32_t saved) { basepri_set(saved); }

// ---- Control timer (PIT channel 0) -------------------------------------------
// Calls fn every period_us at PRIO_CONTROL, as the Arduino build's IntervalTimer.
void control_timer_start(void (*fn)(void), uint32_t period_us);
void control_timer_period(uint32_t period_us);  // takes effect after the current period

// ---- Watchdog (RTWDOG / WDOG3) -----------------------------------------------
bool watchdog_start(uint32_t ms);  // up to 2 s; call again to change it; false if it could not be unlocked
void watchdog_feed(void);          // one 32-bit write: safe from any context

// ---- LED (pin 13) ------------------------------------------------------------
void led_init(void);
void led_set(bool on);

// ---- Reboots -----------------------------------------------------------------
void reboot(void) __attribute__((noreturn));
void reboot_bootloader(void) __attribute__((noreturn));  // into the Teensy's bootloader (program mode),
                                                         // after on_bootloader() (main.c stops the motors)
// After a reset caused by a fault: what it was, once (startup.c). False otherwise.
bool crash_report(char *text, int n);
// Why the chip last reset (SRC_SRSR: "watchdog ...", "power-on or brown-out", ... and the register's
// value). The first call reads and clears it, so call it at boot; later calls give the same text.
const char *reset_cause(void);
