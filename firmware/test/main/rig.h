// Shared test rig for the differential test of src/main.c against ../teensy/src/del2/main.cpp
// (README in run.sh). Both firmwares run on it in the same simulated time, against the same
// simulated servos, USB host, EEPROM, display, hall sensor, EMG and voice events; their outputs
// (USB lines, LED, frames, EEPROM) must be byte-identical.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern uint64_t rig_us;  // simulated time
#define RIG_F_CPU 151200000u
uint32_t rig_cycles(void);

// The control timer and the lock (BASEPRI): the timer fires between loop() passes when due.
extern void (*rig_timer_fn)(void);
extern uint32_t rig_timer_period, rig_timer_next_period;
extern uint64_t rig_timer_next;
extern uint32_t rig_basepri;
extern int rig_in_isr;
void rig_timer_start(void (*fn)(void), uint32_t period_us);
void rig_timer_update(uint32_t period_us);
void rig_run(void (*setup)(void), void (*loop)(void), double end_s);

// Servo bus. Register level (the new firmware's fake driver) and packet level (the original's
// Serial4). A missing servo costs RIG_TIMEOUT_US per failed transaction, what SCServo spends.
#define RIG_TIMEOUT_US 2000
bool rig_servo_present(uint8_t id);
bool rig_servo_acks(uint8_t id);  // answers writes (present, response level != 0, not deaf)
bool rig_servo_deaf(uint8_t id);  // response level 1, but not answering writes
int rig_servo_read(uint8_t id, uint8_t reg, uint8_t *data, int n);   // n, or 0 (and the timeout)
int rig_servo_write(uint8_t id, uint8_t reg, const uint8_t *data, int n, bool ack);  // 1 / 0
void rig_servo_packet(const uint8_t *p, int n, uint8_t *reply, int *reply_n);
void rig_bus_check(void);  // flags a bus transaction from loop() outside the lock

// I2C buses 1 (TMAG5273) and 4 (display). Results as Wire's endTransmission().
int rig_i2c_write(int bus, uint8_t addr, const uint8_t *data, int n, bool stop);
int rig_i2c_read(int bus, uint8_t addr, uint8_t *data, int n);

// USB host.
bool rig_usb_connected(void);
int rig_usb_room(void);  // availableForWrite
int rig_usb_available(void);
int rig_usb_read(void);
void rig_usb_write(const void *data, int n);

uint8_t *rig_eeprom(void);  // 4284 bytes, erased at start
int rig_adc(void);          // EMG
void rig_led(int on);

// Audio: blocks of 128 samples arrive every 128 / 48 kHz; how many are due and not yet taken.
int rig_audio_due(uint64_t taken);

// Voice: the scripted detection due now (class, or -1), consumed by the next call.
typedef struct {
  double t;
  int event, word, awake;
} rig_voice_t;
const rig_voice_t *rig_voice_due(void);

#ifdef __cplusplus
}
#endif
