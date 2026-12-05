// From reset to main(): the boot header the i.MX RT boot ROM reads from flash, the vector table,
// memory (FlexRAM split, copy code to ITCM and data to DTCM, clear bss), clocks (ARM core at
// 151.2 MHz, peripheral roots on the 24 MHz crystal, USB PLL), caches and MPU, and the fault
// handlers. Follows the Teensy core's startup.c, bootdata.c and clockspeed.c, minus what this
// firmware doesn't use (external RAM, RTC, PWM, temperature monitor).

#include <errno.h>
#include <stdio.h>
#include <stddef.h>
#include <sys/stat.h>

#include "audio.h"
#include "board.h"

extern int main(void);

extern uint32_t _stextload, _stext, _etext, _sdataload, _sdata, _edata, _sbss, _ebss;
extern uint32_t _flexram_bank_config, _estack, _flashimagelen, _heap_start, _heap_end;

// ---- Boot header (flash offset 0 and 4 KB) ----------------------------------
void ResetHandler(void);

__attribute__((section(".bootdata"), used)) const uint32_t BootData[3] = {
    0x60000000,                  // image start
    (uint32_t)&_flashimagelen,  // image size
    0,
};

__attribute__((section(".csf"), used)) const uint32_t hab_csf[768];  // HAB signature placeholder

__attribute__((section(".ivt"), used)) const uint32_t ImageVectorTable[8] = {
    0x432000D1,                   // header
    (uint32_t)&ResetHandler,      // entry
    0,                            // reserved
    0,                            // DCD
    (uint32_t)BootData,           // boot data
    (uint32_t)ImageVectorTable,   // self
    (uint32_t)hab_csf,            // CSF
    0,                            // reserved
};

// FlexSPI NOR configuration block (RT1060 reference manual 9.6.3): the Teensy 4.1's 8 MB QSPI
// flash, quad read (0xEB) at 133 MHz. The same words as the Teensy core's bootdata.c.
__attribute__((section(".flashconfig"), used)) const uint32_t FlexSPI_NOR_Config[128] = {
    [0x00 / 4] = 0x42464346,  // tag "FCFB"
    [0x04 / 4] = 0x56010000,  // version
    [0x0C / 4] = 0x00020101,  // column address width, data setup/hold time, read sample clock source
    [0x44 / 4] = 0x01060401,  // LUT custom sequences, serial clock frequency, pad type, device type
    [0x50 / 4] = 0x00800000,  // flash A1 size: 8 MB
    [0x80 / 4] = 0x0A1804EB,  // LUT[0]: CMD_SDR(0xEB, 1 pin), RADDR_SDR(24 bits, 4 pins)
    [0x84 / 4] = 0x32041EFF,  // LUT[1]: MODE8_SDR(0xFF, 4 pins), DUMMY_SDR(4, 4 pins)
    [0x88 / 4] = 0x00002601,  // LUT[2]: READ_SDR(1, 4 pins)
    [0x1C0 / 4] = 256,        // page size
    [0x1C4 / 4] = 4096,       // sector size
    [0x1C8 / 4] = 1,          // IP command serial clock frequency
    [0x1D0 / 4] = 0x00010000, // block size
};

// ---- Vector table -------------------------------------------------------------
// Interrupt handlers are defined by the drivers under these names; any other interrupt, and every
// fault, goes to fault_handler().
void fault_handler(void);
void systick_isr(void);
#define WEAK_ISR __attribute__((weak, alias("fault_handler")))
void usb_isr(void) WEAK_ISR;
void pit_isr(void) WEAK_ISR;
void audio_dma_isr(void) WEAK_ISR;

__attribute__((aligned(1024))) static void (*const vectors[16 + NVIC_NUM_INTERRUPTS])(void) = {
    [0] = (void (*)(void))&_estack,
    [1] = ResetHandler,
    [2 ... 15] = fault_handler,  // NMI, HardFault, MemManage, BusFault, UsageFault, SVC, PendSV, ...
    [15] = systick_isr,
    [16 ... 16 + NVIC_NUM_INTERRUPTS - 1] = fault_handler,
    [16 + IRQ_USB1] = usb_isr,
    [16 + IRQ_PIT] = pit_isr,
    [16 + IRQ_DMA_CH0 + AUDIO_DMA_CHANNEL] = audio_dma_isr,
};

// ---- Reset ----------------------------------------------------------------------
static void startup(void);
static void configure_cache(void);
static void usb_pll_start(void);
static void set_arm_clock(void);

// Runs from flash: ITCM and DTCM exist only once the FlexRAM banks are assigned.
__attribute__((section(".startup"), naked)) void ResetHandler(void) {
  IOMUXC_GPR_GPR17 = (uint32_t)&_flexram_bank_config;  // banks: ITCM for the code, the rest DTCM
  IOMUXC_GPR_GPR16 = 0x00200007;                       // use GPR17's split; ITCM and DTCM on
  IOMUXC_GPR_GPR14 = 0x00AA0000;                       // ITCM and DTCM size fields: 512 KB each
  __asm__ volatile("dsb\n isb" ::: "memory");          // the new banks are in place before the stack is used
  __asm__ volatile("mov sp, %0" ::"r"((uint32_t)&_estack) : "memory");
  startup();
  __builtin_unreachable();
}

// no-tree-loop-distribute-patterns: these run before ITCM holds the code, so the compiler must not
// turn their loops into memcpy/memset calls (which live in ITCM).
#define BEFORE_ITCM __attribute__((section(".startup"), noinline, optimize("no-tree-loop-distribute-patterns")))

BEFORE_ITCM static void copy(uint32_t *dst, const uint32_t *src, const uint32_t *end) {
  while (dst < end) *dst++ = *src++;
}

BEFORE_ITCM __attribute__((noreturn)) static void startup(void) {
  PMU_MISC0_SET = 1 << 3;            // bandgap-based bias currents
  CCM_ANALOG_PFD_528 = 0x2018101B;   // PLL2 PFDs: 297, 396, 594, 352 MHz
  CCM_ANALOG_PFD_480 = 0x13110D0C;   // PLL3 PFDs: 454, 508, 664, 720 MHz
  copy(&_stext, &_stextload, &_etext);
  copy(&_sdata, &_sdataload, &_edata);
  for (uint32_t *p = &_sbss; p < &_ebss;) *p++ = 0;
  SCB_CPACR = 0x00F00000;  // FPU on
  for (int i = 0; i < NVIC_NUM_INTERRUPTS; ++i) NVIC_SET_PRIORITY(i, 128);
  SCB_VTOR = (uint32_t)vectors;
  SCB_SHCSR |= SCB_SHCSR_MEMFAULTENA | SCB_SHCSR_BUSFAULTENA | SCB_SHCSR_USGFAULTENA;
  // PIT and GPT (PERCLK), and the UARTs, run from the 24 MHz crystal.
  CCM_CSCMR1 = (CCM_CSCMR1 & ~CCM_CSCMR1_PERCLK_PODF(0x3F)) | CCM_CSCMR1_PERCLK_CLK_SEL;
  CCM_CSCDR1 = (CCM_CSCDR1 & ~CCM_CSCDR1_UART_CLK_PODF(0x3F)) | CCM_CSCDR1_UART_CLK_SEL;
  // GPIO1-4 pins go to the fast GPIO6-9 (single-cycle access).
  IOMUXC_GPR_GPR26 = 0xFFFFFFFF;
  IOMUXC_GPR_GPR27 = 0xFFFFFFFF;
  IOMUXC_GPR_GPR28 = 0xFFFFFFFF;
  IOMUXC_GPR_GPR29 = 0xFFFFFFFF;
  configure_cache();
  // SysTick: 1 kHz from the 100 kHz reference; the cycle counter for micros().
  SYST_RVR = 100000 / 1000 - 1;
  SYST_CVR = 0;
  SYST_CSR = SYST_CSR_TICKINT | SYST_CSR_ENABLE;
  SCB_SHPR3 = (uint32_t)PRIO_SYSTICK << 24 | (uint32_t)PRIO_SYSTICK << 16;  // SysTick, PendSV
  ARM_DEMCR |= ARM_DEMCR_TRCENA;
  ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
  usb_pll_start();
  set_arm_clock();
  main();
  for (;;) __asm__ volatile("wfi");
}

// ---- Caches and MPU (as the Teensy core) ------------------------------------------
#define NOEXEC SCB_MPU_RASR_XN
#define READONLY SCB_MPU_RASR_AP(7)
#define READWRITE SCB_MPU_RASR_AP(3)
#define NOACCESS SCB_MPU_RASR_AP(0)
#define MEM_CACHE_WT (SCB_MPU_RASR_TEX(0) | SCB_MPU_RASR_C)
#define MEM_CACHE_WBWA (SCB_MPU_RASR_TEX(1) | SCB_MPU_RASR_C | SCB_MPU_RASR_B)
#define MEM_NOCACHE SCB_MPU_RASR_TEX(1)
#define DEV_NOCACHE SCB_MPU_RASR_TEX(2)
#define SIZE(log2) (SCB_MPU_RASR_SIZE((log2) - 1) | SCB_MPU_RASR_ENABLE)  // region of 2^log2 bytes
#define REGION(n) (SCB_MPU_RBAR_REGION(n) | SCB_MPU_RBAR_VALID)

FLASHMEM static void configure_cache(void) {
  static const struct {
    uint32_t base, attr;
  } regions[] = {
      {0x00000000, SCB_MPU_RASR_TEX(0) | NOACCESS | NOEXEC | SIZE(32)},  // background: no access
      {0x00000000, MEM_NOCACHE | READONLY | SIZE(19)},                  // ITCM
      {0x00000000, DEV_NOCACHE | NOACCESS | SIZE(5)},                   // trap NULL dereferences
      {0x00200000, MEM_CACHE_WT | READONLY | SIZE(17)},                 // boot ROM
      {0x20000000, MEM_NOCACHE | READWRITE | NOEXEC | SIZE(19)},        // DTCM
      {0, SCB_MPU_RASR_TEX(0) | NOACCESS | NOEXEC | SIZE(5)},           // trap stack overflow (_ebss)
      {0x20200000, MEM_CACHE_WBWA | READWRITE | NOEXEC | SIZE(20)},     // OCRAM
      {0x40000000, DEV_NOCACHE | READWRITE | NOEXEC | SIZE(26)},        // peripherals
      {0x60000000, MEM_CACHE_WBWA | READONLY | SIZE(24)},               // QSPI flash
  };
  SCB_MPU_CTRL = 0;
  for (uint32_t i = 0; i < sizeof regions / sizeof regions[0]; ++i) {
    SCB_MPU_RBAR = (i == 5 ? (uint32_t)&_ebss : regions[i].base) | REGION(i);
    SCB_MPU_RASR = regions[i].attr;
  }
  __asm__ volatile("nop\n nop\n nop\n nop\n nop");  // let the bus writes finish
  SCB_MPU_CTRL = SCB_MPU_CTRL_ENABLE;
  __asm__ volatile("dsb\n isb");
  SCB_CACHE_ICIALLU = 0;
  __asm__ volatile("dsb\n isb");
  SCB_CCR |= SCB_CCR_IC | SCB_CCR_DC;
}

// ---- Clocks -------------------------------------------------------------------------
// USB PLL (PLL3, 480 MHz): powered, locked, not bypassed, USB clocks on (NXP EB790).
FLASHMEM static void usb_pll_start(void) {
  for (;;) {
    const uint32_t n = CCM_ANALOG_PLL_USB1;
    if (n & CCM_ANALOG_PLL_USB1_DIV_SELECT) {  // 528 MHz mode: never meant to be used; start over
      CCM_ANALOG_PLL_USB1_CLR = 0xC000;
      CCM_ANALOG_PLL_USB1_SET = CCM_ANALOG_PLL_USB1_BYPASS;
      CCM_ANALOG_PLL_USB1_CLR = CCM_ANALOG_PLL_USB1_POWER | CCM_ANALOG_PLL_USB1_DIV_SELECT |
                                CCM_ANALOG_PLL_USB1_ENABLE | CCM_ANALOG_PLL_USB1_EN_USB_CLKS;
    } else if (!(n & CCM_ANALOG_PLL_USB1_ENABLE)) {
      CCM_ANALOG_PLL_USB1_SET = CCM_ANALOG_PLL_USB1_ENABLE;
    } else if (!(n & CCM_ANALOG_PLL_USB1_POWER)) {
      CCM_ANALOG_PLL_USB1_SET = CCM_ANALOG_PLL_USB1_POWER;
    } else if (!(n & CCM_ANALOG_PLL_USB1_LOCK)) {
      // wait for lock
    } else if (n & CCM_ANALOG_PLL_USB1_BYPASS) {
      CCM_ANALOG_PLL_USB1_CLR = CCM_ANALOG_PLL_USB1_BYPASS;
    } else if (!(n & CCM_ANALOG_PLL_USB1_EN_USB_CLKS)) {
      CCM_ANALOG_PLL_USB1_SET = CCM_ANALOG_PLL_USB1_EN_USB_CLKS;
    } else {
      return;
    }
  }
}

// ARM core: 24 MHz x 63 / 2 = 756 MHz from the ARM PLL, / 5 = 151.2 MHz (the Teensy core's
// set_arm_clock(150 MHz)); AHB / 1, IPG / 2 = 75.6 MHz; core at 1.05 V. The core runs from
// PERIPH_CLK2 (USB PLL / 4 = 120 MHz) while the ARM PLL is reconfigured.
FLASHMEM static void set_arm_clock(void) {
  const uint32_t mult = 63, div_arm = 5, div_ahb = 1, div_ipg = 2;
  const uint32_t trg = DCDC_REG3_TRG((1050 - 800) / 25);
  CCM_CCGR6 |= CCM_CCGR6_DCDC(CCM_CCGR_ON);
  uint32_t cbcdr = CCM_CBCDR, cbcmr = CCM_CBCMR, dcdc = DCDC_REG3;
  if ((dcdc & DCDC_REG3_TRG_MASK) < trg) {  // raise the voltage before raising the clock
    DCDC_REG3 = (dcdc & ~DCDC_REG3_TRG_MASK) | trg;
    while (!(DCDC_REG0 & DCDC_REG0_STS_DC_OK)) {
    }
  }
  if (!(cbcdr & CCM_CBCDR_PERIPH_CLK_SEL)) {
    cbcdr = (cbcdr & ~CCM_CBCDR_PERIPH_CLK2_PODF_MASK) | CCM_CBCDR_PERIPH_CLK2_PODF(3);
    CCM_CBCDR = cbcdr;
    if ((cbcmr & CCM_CBCMR_PERIPH_CLK2_SEL_MASK) != CCM_CBCMR_PERIPH_CLK2_SEL(0)) {
      CCM_CBCMR = (cbcmr & ~CCM_CBCMR_PERIPH_CLK2_SEL_MASK) | CCM_CBCMR_PERIPH_CLK2_SEL(0);
      while (CCM_CDHIPR & CCM_CDHIPR_PERIPH2_CLK_SEL_BUSY) {
      }
    }
    cbcdr |= CCM_CBCDR_PERIPH_CLK_SEL;
    CCM_CBCDR = cbcdr;
    while (CCM_CDHIPR & CCM_CDHIPR_PERIPH_CLK_SEL_BUSY) {
    }
  }
  const uint32_t pll_mask = CCM_ANALOG_PLL_ARM_LOCK | CCM_ANALOG_PLL_ARM_BYPASS | CCM_ANALOG_PLL_ARM_ENABLE |
                            CCM_ANALOG_PLL_ARM_POWERDOWN | CCM_ANALOG_PLL_ARM_DIV_SELECT_MASK;
  if ((CCM_ANALOG_PLL_ARM & pll_mask) !=
      (CCM_ANALOG_PLL_ARM_LOCK | CCM_ANALOG_PLL_ARM_ENABLE | CCM_ANALOG_PLL_ARM_DIV_SELECT(mult))) {
    CCM_ANALOG_PLL_ARM = CCM_ANALOG_PLL_ARM_POWERDOWN;
    CCM_ANALOG_PLL_ARM = CCM_ANALOG_PLL_ARM_ENABLE | CCM_ANALOG_PLL_ARM_DIV_SELECT(mult);
    while (!(CCM_ANALOG_PLL_ARM & CCM_ANALOG_PLL_ARM_LOCK)) {
    }
  }
  if ((CCM_CACRR & CCM_CACRR_ARM_PODF_MASK) != div_arm - 1) {
    CCM_CACRR = CCM_CACRR_ARM_PODF(div_arm - 1);
    while (CCM_CDHIPR & CCM_CDHIPR_ARM_PODF_BUSY) {
    }
  }
  if ((cbcdr & CCM_CBCDR_AHB_PODF_MASK) != CCM_CBCDR_AHB_PODF(div_ahb - 1)) {
    cbcdr = (cbcdr & ~CCM_CBCDR_AHB_PODF_MASK) | CCM_CBCDR_AHB_PODF(div_ahb - 1);
    CCM_CBCDR = cbcdr;
    while (CCM_CDHIPR & CCM_CDHIPR_AHB_PODF_BUSY) {
    }
  }
  if ((cbcdr & CCM_CBCDR_IPG_PODF_MASK) != CCM_CBCDR_IPG_PODF(div_ipg - 1)) {
    cbcdr = (cbcdr & ~CCM_CBCDR_IPG_PODF_MASK) | CCM_CBCDR_IPG_PODF(div_ipg - 1);
    CCM_CBCDR = cbcdr;
  }
  CCM_CBCDR &= ~CCM_CBCDR_PERIPH_CLK_SEL;  // back to the ARM PLL
  while (CCM_CDHIPR & CCM_CDHIPR_PERIPH_CLK_SEL_BUSY) {
  }
  dcdc = DCDC_REG3;
  if ((dcdc & DCDC_REG3_TRG_MASK) > trg) {  // lower the voltage after lowering the clock
    DCDC_REG3 = (dcdc & ~DCDC_REG3_TRG_MASK) | trg;
    while (!(DCDC_REG0 & DCDC_REG0_STS_DC_OK)) {
    }
  }
}

// ---- Faults ----------------------------------------------------------------------
// Any fault or unexpected interrupt: keep a crash record for the next boot (crash_report()), then
// reset (main() then zeroes the servos' duty first thing), or in a DEV build go to the bootloader,
// so a crashing build can be reflashed without the button.
typedef struct {
  uint32_t magic, ipsr, cfsr, hfsr, mmfar, bfar, pc, lr, xpsr;
} Crash;
#define CRASH ((volatile Crash *)0x2027FFC0)  // the end of OCRAM, outside the heap: survives a reset
#define CRASH_MAGIC 0xC4A54ED1

__attribute__((naked)) void fault_handler(void) {
  __asm__ volatile(
      "tst lr, #4\n"  // which stack holds the exception frame
      "ite eq\n"
      "mrseq r0, msp\n"
      "mrsne r0, psp\n"
      "b fault_record\n");
}

__attribute__((used, noreturn)) void fault_record(const uint32_t *frame) {
  irq_disable();
  uint32_t ipsr;
  __asm__ volatile("mrs %0, ipsr" : "=r"(ipsr));
  CRASH->ipsr = ipsr;
  CRASH->cfsr = SCB_CFSR;
  CRASH->hfsr = SCB_HFSR;
  CRASH->mmfar = SCB_MMFAR;
  CRASH->bfar = SCB_BFAR;
  CRASH->pc = frame[6];
  CRASH->lr = frame[5];
  CRASH->xpsr = frame[7];  // its low byte: the exception the faulting code was in (0: none)
  CRASH->magic = CRASH_MAGIC;
  for (uint32_t a = (uint32_t)CRASH; a < (uint32_t)(CRASH + 1); a += 32) {
    SCB_CACHE_DCCIMVAC = a;  // OCRAM is cached: write the record out before resetting
  }
  __asm__ volatile("dsb" ::: "memory");
  if (DEV) reboot_bootloader();
  reboot();
}

bool crash_report(char *text, int n) {
  if (CRASH->magic != CRASH_MAGIC) return false;
  snprintf(text, n, "fault (exception %lu, in exception %lu) at pc 0x%08lX, lr 0x%08lX; CFSR 0x%08lX HFSR 0x%08lX MMFAR 0x%08lX BFAR 0x%08lX",
           (unsigned long)CRASH->ipsr, (unsigned long)(CRASH->xpsr & 0x1FF), (unsigned long)CRASH->pc, (unsigned long)CRASH->lr, (unsigned long)CRASH->cfsr,
           (unsigned long)CRASH->hfsr, (unsigned long)CRASH->mmfar, (unsigned long)CRASH->bfar);
  CRASH->magic = 0;
  SCB_CACHE_DCCIMVAC = (uint32_t)CRASH;
  return true;
}

// ---- newlib system calls ------------------------------------------------------------
// The heap (newlib's printf of floats and strtof allocate a little) is the rest of OCRAM.
void *_sbrk(int incr) {
  static char *top = (char *)&_heap_start;
  char *prev = top;
  if (incr < 0 || top + incr > (char *)&_heap_end) {
    errno = ENOMEM;
    return (void *)-1;
  }
  top += incr;
  return prev;
}

int _write(int fd, const void *buf, size_t n) { (void)fd, (void)buf; return (int)n; }
int _read(int fd, void *buf, size_t n) { (void)fd, (void)buf, (void)n; return 0; }
int _close(int fd) { (void)fd; return -1; }
int _lseek(int fd, int off, int whence) { (void)fd, (void)off, (void)whence; return 0; }
int _fstat(int fd, struct stat *st) { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid, (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; reboot(); }
