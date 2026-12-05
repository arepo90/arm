// For the host test: the real imxrt.h, with FlexSPI, the data cache maintenance and the interrupt
// mask taken over by test.c's model of FlexSPI and the flash behind it.
#pragma once

#define arm_dcache_delete arm_dcache_delete_unused
#include "../../../include/imxrt.h"
#undef arm_dcache_delete
#undef IMXRT_FLEXSPI
#undef __disable_irq
#undef __enable_irq

IMXRT_REGISTER32_t *sim_flexspi(void);  // every FlexSPI register access goes through it
void sim_irq(int on);
void arm_dcache_delete(void *addr, uint32_t size);

#define IMXRT_FLEXSPI (*sim_flexspi())
#define __disable_irq() sim_irq(0)
#define __enable_irq() sim_irq(1)
