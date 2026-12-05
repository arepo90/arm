// Fake Audio Library on the rig: zero blocks at 48 kHz.
#pragma once
#include "Arduino.h"

#define AUDIO_BLOCK_SAMPLES 128
inline void AudioMemory(int) {}
class AudioStream {};
class AudioInputI2S : public AudioStream {};
class AudioConnection {
public:
  AudioConnection(AudioStream &, int, AudioStream &, int) {}
};
class AudioRecordQueue : public AudioStream {
  bool running = false;
  uint64_t taken = 0;
  int16_t block[AUDIO_BLOCK_SAMPLES] = {};
public:
  void begin() { running = true; taken = rig_us * 48000 / 1000000 / 128; }
  int available() { return running ? rig_audio_due(taken) : 0; }
  int16_t *readBuffer() { return block; }
  void freeBuffer() { ++taken; }
};
