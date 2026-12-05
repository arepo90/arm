// ADC2, single blocking conversions: 12 bits, 4-sample hardware average, as the Teensy core's
// analogRead() with analogReadResolution(12). A conversion takes 22.8 us (measured on ADC1, set up
// the same). ADC2: the EMG input, pin 38 (A14), is on it only.
#pragma once

#include <stdint.h>

#define ADC_PIN38 1  // A14: GPIO_AD_B1_12 = ADC2 channel 1 (the EMG input)

void adc_init(void);
uint16_t adc_read(uint8_t channel);  // 0..4095
