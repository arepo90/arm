// ADC2 (adc.h), set up as the Teensy core's analog_init() leaves it and analogReadResolution(12)
// changes it, read as its analogRead().

#include "adc.h"

#include "board.h"

void adc_init(void) {
  CCM_CCGR1 |= CCM_CCGR1_ADC2(CCM_CCGR_ON);
  // analog_init(): its own asynchronous clock (ADACK, high-speed: ~20 MHz) / 2; 10 bits with a
  // long sample (ADLSMP + ADSTS 2: 20 clocks); averaging of 4 (AVGS 0); calibrated in that mode.
  const uint32_t clock = ADC_CFG_ADHSC | ADC_CFG_ADIV(1) | ADC_CFG_ADICLK(3) | ADC_CFG_AVGS(0);
  ADC2_CFG = clock | ADC_CFG_MODE(1) | ADC_CFG_ADSTS(2) | ADC_CFG_ADLSMP;
  ADC2_GC = ADC_GC_AVGE | ADC_GC_CAL;
  while (ADC2_GC & ADC_GC_CAL) {
  }
  // analogReadResolution(12): 12 bits, the longest sample (ADSTS 3: 24 clocks).
  ADC2_CFG = clock | ADC_CFG_MODE(2) | ADC_CFG_ADSTS(3) | ADC_CFG_ADLSMP;
  // analogRead() on pin 38 turns off the pad's keeper (its reset state), which would pull the
  // input toward its last level.
  if ((IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_12 & (IOMUXC_PAD_PUE | IOMUXC_PAD_PKE)) == IOMUXC_PAD_PKE)
    IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_12 &= ~IOMUXC_PAD_PKE;
}

uint16_t adc_read(uint8_t channel) {
  ADC2_HC0 = channel;  // starts a conversion (software trigger), interrupt off
  while (!(ADC2_HS & ADC_HS_COCO0)) {
  }
  return ADC2_R0;
}
