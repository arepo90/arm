// board.h for the host (test/main): the same interface as src/board.h, on the rig's time.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rig.h"

#define F_CPU 151200000u
#define F_BUS (F_CPU / 2)
#define F_OSC 24000000u
#define PRIO_SYSTICK 32
#define PRIO_USB 128
#define PRIO_DMA 128
#define PRIO_CONTROL 160
#define DEV 0
#define DMAMEM
#define FLASHMEM

static inline uint32_t millis(void) { return (uint32_t)(rig_us / 1000); }
static inline uint32_t micros(void) { return (uint32_t)rig_us; }
static inline void delay_ms(uint32_t ms) { rig_us += ms * 1000ull; }
static inline void delay_us(uint32_t us) { rig_us += us; }
static inline uint32_t cycles(void) { return rig_cycles(); }

static inline uint32_t control_lock(void) {
  const uint32_t saved = rig_basepri;
  if (!saved || saved > PRIO_CONTROL) rig_basepri = PRIO_CONTROL;
  return saved;
}
static inline void control_unlock(uint32_t saved) { rig_basepri = saved; }

static inline void control_timer_start(void (*fn)(void), uint32_t period_us) { rig_timer_start(fn, period_us); }
static inline void control_timer_period(uint32_t period_us) { rig_timer_update(period_us); }

static inline bool watchdog_start(uint32_t ms) { (void)ms; return false; }  // as the original on the host
static inline bool crash_report(char *text, int n) { (void)text, (void)n; return false; }
static inline const char *reset_cause(void) { return NULL; }  // the original prints none
static inline void watchdog_feed(void) {}

static inline void led_init(void) {}
static inline void led_set(bool on) { rig_led(on); }
