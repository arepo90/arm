// I2S microphone input: SAI1 receiving 2 x 32-bit slots per frame at 48 kHz (MCLK 12.288 MHz from
// the audio PLL, BCLK 3.072 MHz on pin 21, LRCLK on pin 20, data on pin 8), the top 16 bits of
// each slot moved by eDMA into a ring buffer. The same format as the Arduino Audio library's
// AudioInputI2S with AUDIO_SAMPLE_RATE_EXACT 48000.
#pragma once

#include <stdint.h>

#define AUDIO_RATE 48000
#define AUDIO_BLOCK 128  // samples per channel per block, as the Audio library
#define AUDIO_DMA_CHANNEL 0  // its eDMA channel (startup.c's vector table routes it to audio_dma_isr())

void audio_init(void);  // starts recording

// The oldest block not read yet, both channels. 0 if none is complete yet. If the reader fell
// more than the ring behind, the oldest blocks are skipped (counted in audio_dropped()).
int audio_read(int16_t left[AUDIO_BLOCK], int16_t right[AUDIO_BLOCK]);
uint32_t audio_dropped(void);
