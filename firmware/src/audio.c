// I2S microphone input on SAI1, as the Audio library's AudioInputI2S::begin() and
// AudioOutputI2S::config_i2s() with AUDIO_SAMPLE_RATE_EXACT 48000. As there, the receiver is the
// master (it makes BCLK and LRCLK on its own RX_BCLK / RX_SYNC pins); the transmitter is unused.
// The eDMA copies the top half of every 32-bit slot into a ring of blocks forever: the destination
// address wraps around the ring by itself (modulo), so the channel never needs reprogramming.

#include "audio.h"

#include "board.h"

#define RING_BLOCKS 64  // ~170 ms
#define BLOCK_SAMPLES (2 * AUDIO_BLOCK)  // L, R interleaved
#define RING_BYTES (RING_BLOCKS * BLOCK_SAMPLES * 2)
#define MARGIN 2  // blocks kept clear of the one the DMA is writing

// DTCM: not cached, so no cache maintenance; aligned to its size for the DMA's address modulo.
static int16_t ring[RING_BLOCKS][BLOCK_SAMPLES] __attribute__((aligned(RING_BYTES)));
static volatile uint32_t blocks_done;  // blocks completed by the DMA
static uint32_t blocks_read, dropped;

// Counts from where the DMA writes now, not one per interrupt: interrupts held off for more than a
// block (a flash erase) would otherwise lose count of the blocks completed meanwhile.
void audio_dma_isr(void) {
  DMA_CINT = AUDIO_DMA_CHANNEL;
  const uint32_t at = ((uint32_t)IMXRT_DMA_TCD[AUDIO_DMA_CHANNEL].DADDR - (uint32_t)ring) / sizeof ring[0];
  blocks_done = blocks_done + (at - blocks_done) % RING_BLOCKS;
  __asm__ volatile("dsb");  // the request is clear before returning, or the interrupt re-enters
}

void audio_init(void) {
  CCM_CCGR5 |= CCM_CCGR5_SAI1(CCM_CCGR_ON) | CCM_CCGR5_DMA(CCM_CCGR_ON);  // DMA includes the DMAMUX

  // Audio PLL (PLL4): 24 MHz x (28 + 6720 / 10000) = 688.128 MHz (it must be 648..1296), no post
  // dividers. Then SAI1_CLK_ROOT = PLL4 / 4 / 14 = 12.288 MHz = 256 x 48 kHz: the MCLK.
  CCM_ANALOG_PLL_AUDIO = CCM_ANALOG_PLL_AUDIO_BYPASS | CCM_ANALOG_PLL_AUDIO_ENABLE |
                         CCM_ANALOG_PLL_AUDIO_POST_DIV_SELECT(2) | CCM_ANALOG_PLL_AUDIO_DIV_SELECT(28);
  CCM_ANALOG_PLL_AUDIO_NUM = 6720;
  CCM_ANALOG_PLL_AUDIO_DENOM = 10000;
  while (!(CCM_ANALOG_PLL_AUDIO & CCM_ANALOG_PLL_AUDIO_LOCK)) {
  }
  CCM_ANALOG_MISC2 &= ~(CCM_ANALOG_MISC2_DIV_MSB | CCM_ANALOG_MISC2_DIV_LSB);  // audio divider / 1
  CCM_ANALOG_PLL_AUDIO &= ~CCM_ANALOG_PLL_AUDIO_BYPASS;
  CCM_CSCMR1 = (CCM_CSCMR1 & ~CCM_CSCMR1_SAI1_CLK_SEL_MASK) | CCM_CSCMR1_SAI1_CLK_SEL(2);  // PLL4
  CCM_CS1CDR = (CCM_CS1CDR & ~(CCM_CS1CDR_SAI1_CLK_PRED_MASK | CCM_CS1CDR_SAI1_CLK_PODF_MASK)) |
               CCM_CS1CDR_SAI1_CLK_PRED(4 - 1) | CCM_CS1CDR_SAI1_CLK_PODF(14 - 1);
  // SAI1's MCLK1 is SAI1_CLK_ROOT, MCLK direction out. The MCLK pin itself (23) stays off: the mic
  // doesn't take it (the Arduino build drove it).
  IOMUXC_GPR_GPR1 = (IOMUXC_GPR_GPR1 & ~IOMUXC_GPR_GPR1_SAI1_MCLK1_SEL_MASK) | IOMUXC_GPR_GPR1_SAI1_MCLK_DIR |
                    IOMUXC_GPR_GPR1_SAI1_MCLK1_SEL(0);

  // Pins, all ALT3: 8 = GPIO_B1_00 SAI1_RX_DATA00 (that pad selected as its input), 20 = GPIO_AD_B1_10
  // SAI1_RX_SYNC (LRCLK), 21 = GPIO_AD_B1_11 SAI1_RX_BCLK. The clocks are outputs: their input
  // selects don't matter.
  IOMUXC_SW_MUX_CTL_PAD_GPIO_B1_00 = 3;
  IOMUXC_SAI1_RX_DATA0_SELECT_INPUT = 2;
  IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_10 = 3;
  IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_11 = 3;

  // Receiver: asynchronous (its own clocks), BCLK from MCLK1 / ((1 + 1) x 2) = 3.072 MHz, generated
  // here, inputs sampled on its rising edge (BCP); frames of 2 words of 32 bits, MSB first, frame
  // sync 32 bits wide, one bit early, active low (I2S: left while LRCLK is low), generated here.
  // Channel 0 on; FIFO request above 16 words of the 32.
  I2S1_RMR = 0;
  I2S1_RCR1 = I2S_RCR1_RFW(16);
  I2S1_RCR2 = I2S_RCR2_SYNC(0) | I2S_RCR2_BCP | I2S_RCR2_MSEL(1) | I2S_RCR2_BCD | I2S_RCR2_DIV(1);
  I2S1_RCR3 = I2S_RCR3_RCE;
  I2S1_RCR4 = I2S_RCR4_FRSZ(2 - 1) | I2S_RCR4_SYWD(32 - 1) | I2S_RCR4_MF | I2S_RCR4_FSE | I2S_RCR4_FSP |
              I2S_RCR4_FSD;
  I2S1_RCR5 = I2S_RCR5_WNW(32 - 1) | I2S_RCR5_W0W(32 - 1) | I2S_RCR5_FBT(32 - 1);

  // eDMA: each request moves the upper 16 bits of one received word (RDR0 + 2: little endian) to the
  // next ring sample; a major loop is one block; the destination wraps every RING_BYTES (DMOD).
  DMA_CR = DMA_CR_GRP1PRI | DMA_CR_EMLM | DMA_CR_EDBG;  // as the Teensy core: group priorities 1/0,
                                                         // minor loop mapping, paused in debug halt
  volatile IMXRT_DMA_TCD_t *tcd = &IMXRT_DMA_TCD[AUDIO_DMA_CHANNEL];
  tcd->SADDR = (volatile uint8_t *)&I2S1_RDR0 + 2;
  tcd->SOFF = 0;
  tcd->ATTR = DMA_TCD_ATTR_SSIZE(DMA_TCD_ATTR_SIZE_16BIT) | DMA_TCD_ATTR_DSIZE(DMA_TCD_ATTR_SIZE_16BIT) |
              DMA_TCD_ATTR_DMOD(__builtin_ctz(RING_BYTES));
  tcd->NBYTES_MLNO = 2;
  tcd->SLAST = 0;
  tcd->DADDR = ring;
  tcd->DOFF = 2;
  tcd->CITER_ELINKNO = BLOCK_SAMPLES;
  tcd->DLASTSGA = 0;  // the modulo already wraps
  tcd->BITER_ELINKNO = BLOCK_SAMPLES;
  tcd->CSR = DMA_TCD_CSR_INTMAJOR;
  volatile uint32_t *mux = &DMAMUX_CHCFG0 + AUDIO_DMA_CHANNEL;
  *mux = 0;
  *mux = DMAMUX_SOURCE_SAI1_RX | DMAMUX_CHCFG_ENBL;
  NVIC_SET_PRIORITY(IRQ_DMA_CH0 + AUDIO_DMA_CHANNEL, PRIO_DMA);
  NVIC_ENABLE_IRQ(IRQ_DMA_CH0 + AUDIO_DMA_CHANNEL);
  DMA_SERQ = AUDIO_DMA_CHANNEL;

  // Start: receiver and its bit clock on, FIFO DMA requests on, FIFO emptied.
  I2S1_RCSR = I2S_RCSR_RE | I2S_RCSR_BCE | I2S_RCSR_FRDE | I2S_RCSR_FR;
}

int audio_read(int16_t left[AUDIO_BLOCK], int16_t right[AUDIO_BLOCK]) {
  const uint32_t done = blocks_done;
  if (done == blocks_read) return 0;
  if (done - blocks_read > RING_BLOCKS - MARGIN) {  // the DMA is about to overwrite it: skip ahead
    dropped += done - blocks_read - (RING_BLOCKS - MARGIN);
    blocks_read = done - (RING_BLOCKS - MARGIN);
  }
  __asm__ volatile("dmb" ::: "memory");  // read the block after the count that says it's complete
  const int16_t *p = ring[blocks_read % RING_BLOCKS];
  for (int i = 0; i < AUDIO_BLOCK; ++i) {
    left[i] = p[2 * i];
    right[i] = p[2 * i + 1];
  }
  ++blocks_read;
  return 1;
}

uint32_t audio_dropped(void) { return dropped; }
