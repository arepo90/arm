// servo_bus.c's view of the Teensy, simulated (wire.c): the real register constants, the LPUART3,
// clock gate and pad registers redirected to the model, and the cycle counter in simulated time.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "imxrt.h"

#define F_CPU 151200000u
#define F_OSC 24000000u

enum { R_GLOBAL, R_PINCFG, R_BAUD, R_STAT, R_CTRL, R_DATA, R_FIFO, R_WATER, R_OTHER };
volatile uint32_t *sim_reg(int r);
uint32_t sim_cycles(void);
static inline uint32_t cycles(void) { return sim_cycles(); }

#undef LPUART3_GLOBAL
#undef LPUART3_PINCFG
#undef LPUART3_BAUD
#undef LPUART3_STAT
#undef LPUART3_CTRL
#undef LPUART3_DATA
#undef LPUART3_FIFO
#undef LPUART3_WATER
#undef CCM_CCGR0
#undef IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_06
#undef IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_06
#undef IOMUXC_LPUART3_TX_SELECT_INPUT
#define LPUART3_GLOBAL (*sim_reg(R_GLOBAL))
#define LPUART3_PINCFG (*sim_reg(R_PINCFG))
#define LPUART3_BAUD (*sim_reg(R_BAUD))
#define LPUART3_STAT (*sim_reg(R_STAT))
#define LPUART3_CTRL (*sim_reg(R_CTRL))
#define LPUART3_DATA (*sim_reg(R_DATA))
#define LPUART3_FIFO (*sim_reg(R_FIFO))
#define LPUART3_WATER (*sim_reg(R_WATER))
#define CCM_CCGR0 (*sim_reg(R_OTHER))
#define IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_06 (*sim_reg(R_OTHER))
#define IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_06 (*sim_reg(R_OTHER))
#define IOMUXC_LPUART3_TX_SELECT_INPUT (*sim_reg(R_OTHER))
