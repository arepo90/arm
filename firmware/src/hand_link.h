// The phone link: the Teensy and the display's ESP32 (I2C slave 0x42, beside the e-ink frames of
// epd_link.h) exchange it over I2C; the ESP32 relays it to the companion app over Bluetooth LE.
// One header for both sides (the ESP32 firmware ../../pantalla includes it) and the reference for
// the app's decoder (../../companion/src/link.ts) and the laptop bridge.
//
// Teensy -> ESP32 (writes; only while a phone is connected):
//   'T', HL_VERSION, telemetry (HL_TELEMETRY_BYTES), crc   every period the phone asks for
//   'V', voice (HL_VOICE_BYTES), crc                       after each run of the voice network (160 ms)
//   'F', n, HL_F_FRAMES spectrogram frames, crc            every 40 ms: the voice's log-mel frames
//   'H', n, HL_H_SAMPLES field readings, crc               every 50 ms: the hall sensor's X, Y, Z
//   'G', n, env, threshold, HL_G_SAMPLES EMG readings, crc every 40 ms: the EMG input (pin 38)
//   'M', n, n bytes of text, crc                           the console's lines ('#', OK, ERR, P), each
//                                                          ending in '\n'; a line may span packets
//   'K', seq, crc                                          the command chunk seq was taken
// ESP32 -> Teensy (the Teensy reads HL_MAILBOX_BYTES every 50 ms with a phone, 500 ms without):
//   'R', flags, seq, period, streams, n, text (HL_CMD_CHUNK), crc
//   flags: HL_PHONE a phone is connected and subscribed to the notifications; HL_CMD text holds n
//   bytes of a command line, chunk seq (1..255); HL_MORE the line goes on in the next chunk.
//   period: telemetry period, 10 ms units (0: none). streams: HL_ST_* bits, the optional packets
//   the phone wants ('V', 'F', 'H', 'G'; the app asks only while a view shows them). The ESP32
//   keeps a chunk in the mailbox until the Teensy acknowledges its seq; the Teensy runs each
//   command line once, right after its 'K' (a repeated seq is only acknowledged again); a good
//   mailbox without HL_CMD makes it forget the last seq (a restarted ESP32 counts from anywhere).
// Timing: the Teensy leaves 2 ms after the end of any write to 0x42 (link or e-ink) before the
// next write or mailbox read: the ESP32's I2C task must take each packet out of its 128-byte buffer.
// crc is the CRC-8 of the bytes before it (epd_crc8). The classic ESP32 can't answer a read on
// demand: it loads the next mailbox ahead (after each read, and when it changes), so a read can
// catch a stale or torn one: the crc rejects it, the next poll gets it.
//
// Over Bluetooth (the Nordic UART service's UUIDs, so generic BLE terminal apps work too):
//   phone -> ESP32 (write): text lines ending in '\n', the Teensy's USB commands; lines starting
//   with '@' are for the ESP32: "@period <ms>" sets the telemetry period (default 100),
//   "@streams <bits>" the HL_ST_* streams (default HL_ST_VOICE).
//   ESP32 -> phone (notify): the packets above without their crc ('T', 'V', 'F', 'H', 'G', 'M'; not 'K'), and
//   the ESP32's own 'E', HL_VERSION, status (HL_STATUS_BYTES) every second. A frame's length
//   follows from its type, so the app reads them as one stream (a notification may hold several
//   frames, or part of one when the MTU is small).
//
// Numbers are little-endian; i16 signed, u16/u32 unsigned. Offsets below are into the payload,
// after the type byte (and the version byte for 'T' and 'E'), except the mailbox's HL_R_*, which
// count from its 'R'.
#pragma once

#include <stdint.h>

#include "epd_link.h"  // epd_crc8()

#define HL_VERSION 1

// ---- 'T' telemetry ----------------------------------------------------------------------------
#define HL_T_MS 0         // u32 Teensy uptime, ms
#define HL_T_ACTION 4     // u8 what the hand does, the screen's word: HL_DO_*
#define HL_T_ELBOW 5      // u8 the elbow input: HL_ELBOW_*
#define HL_T_INPUTS 6     // u8 HL_IN_* bits
#define HL_T_CLOSURE 7    // u8 elbow closure % (HL_NONE: no reading)
#define HL_T_FIELD 8      // u16 filtered |B|, 0.01 mT
#define HL_T_BATTERY 10   // u8 battery % of a 2S LiPo (HL_NONE: no supply)
#define HL_T_LOAD 11      // u8 loop()'s CPU load (the voice), %
#define HL_T_EMG 12       // u16 EMG level: the reading low-passed (emg_env_tau), ADC counts; 0 while the
                          // input isn't read (in_emg 0 and no HL_ST_EMG)
#define HL_T_EMG_THR 14   // u16 the clench line emg_clench, ADC counts (0: not calibrated; the relax line
                          // emg_relax comes in P lines)
#define HL_T_GRIP 16      // u16 the grip setting, mN*m
#define HL_T_GRIP_MAX 18  // u16 grip_max (the elbow fully bent), mN*m
#define HL_T_HEARD 20     // u8 the last command word heard (voice class, HL_NONE: none yet)
#define HL_T_HEARD_N 21   // u8 words heard so far (wraps): a new one even when it is the same word
#define HL_T_SERVOS 22    // HL_SERVOS x HL_SERVO_BYTES
#define HL_SERVOS 3
// Per servo:
#define HL_S_ID 0        // u8
#define HL_S_LINK 1      // u8 0 offline, 1 idle (position mode), 2 active (Teensy control)
#define HL_S_MODE 2      // i8 hc_mode (0 off, 1 hold, 2 open, 3 home, 4 torque, 5 cal, 6 approach,
                         //    7 grip, 8 release, 9 track, 10 find); -1 not active
#define HL_S_FLAGS 3     // u8 HL_SF_* bits
#define HL_S_DEG 4       // i16 angle, 0.1 deg (positive closes)
#define HL_S_REF 6       // i16 the impedance target, 0.1 deg
#define HL_S_LIMIT 8     // i16 the closed limit, 0.1 deg (0: none)
#define HL_S_MA 10       // i16 motor current, mA
#define HL_S_REF_MA 12   // i16 its reference, mA
#define HL_S_DUTY 14     // i16 PWM duty, 0.1 %
#define HL_S_TORQUE 16   // i16 motor torque, mN*m
#define HL_S_OBJECT 18   // i16 torque on the object (above the spring baseline), mN*m
#define HL_S_GRIP 20     // i16 the grip asked for while gripping, mN*m
#define HL_S_VOLTS 22    // u8 supply, 0.1 V
#define HL_S_TEMP 23     // u8 deg C
#define HL_S_ALARM 24    // u8 the servo's alarm bits
#define HL_SERVO_BYTES 25
#define HL_TELEMETRY_BYTES (HL_T_SERVOS + HL_SERVOS * HL_SERVO_BYTES)  // 97

#define HL_NONE 255
enum { HL_DO_NO_POWER, HL_DO_HOMING, HL_DO_CLOSING, HL_DO_OPENING, HL_DO_GRIPPING, HL_DO_CHECK_HAND,
       HL_DO_HOLDING, HL_DO_OPEN, HL_DO_MOTORS_OFF };
enum { HL_ELBOW_OFF, HL_ELBOW_NO_SENSOR, HL_ELBOW_UNCALIBRATED, HL_ELBOW_FOLLOWING, HL_ELBOW_PAUSED,
       HL_ELBOW_BEND_IT, HL_ELBOW_STRAIGHTEN, HL_ELBOW_HELD /* voice hold or stop: until another command */ };
enum { HL_IN_VOICE = 1, HL_IN_AWAKE = 2, HL_IN_EMG = 4, HL_IN_HALL = 8, HL_IN_HALL_FOUND = 16,
       HL_IN_FOLLOWING = 32, HL_IN_HALL_FAKE = 64 };
enum { HL_SF_HOMED = 1, HL_SF_TABLE = 2, HL_SF_LIMIT = 4, HL_SF_DIR = 8, HL_SF_HOMING = 16, HL_SF_CHECK = 32 };

// ---- 'V' voice --------------------------------------------------------------------------------
#define HL_V_RUN 0        // u8 network runs (wraps)
#define HL_V_AWAKE 1      // u8 runs left listening for a command after the wake word (0 asleep)
#define HL_V_LEVEL 2      // i8 the newest 20 ms frame's level, dBFS
#define HL_V_PEAK 3       // i8 the loudest frame of the network's 1 s window, dBFS
#define HL_V_NOISE 4      // i8 the tracked noise floor, dBFS
#define HL_V_THRESHOLD 5  // u8 the detection threshold, %
#define HL_V_PROBS 6      // HL_VOICE_CLASSES x u8: each class's probability x 255 (lib/kws/kws_labels.h order)
#define HL_VOICE_CLASSES 20
#define HL_VOICE_BYTES (HL_V_PROBS + HL_VOICE_CLASSES)  // 26

// ---- 'F' spectrogram (HL_ST_SPECTRO) ---------------------------------------------------------
// n: the first frame's number (wraps); then HL_F_FRAMES frames of HL_F_BANDS log-mel bands (60 Hz
// to 7 kHz, low first, the voice network's input every 20 ms), each band's energy in dB as
// u8 = 2 x (dB + 100), clamped (0.5 dB steps, -100..+27.5 dB).
#define HL_F_BANDS 40
#define HL_F_FRAMES 2
#define HL_SPECTRO_BYTES (1 + HL_F_FRAMES * HL_F_BANDS)  // 81

// ---- 'H' magnetic field (HL_ST_FIELD) ---------------------------------------------------------
// n: the first reading's number (wraps); then HL_H_SAMPLES readings (100 Hz) of X, Y, Z as i16,
// 0.01 mT.
#define HL_H_SAMPLES 5
#define HL_FIELD_BYTES (1 + HL_H_SAMPLES * 6)  // 31

// ---- 'G' EMG (HL_ST_EMG) ----------------------------------------------------------------------
// n: the first reading's number (wraps); env, threshold: u16, the EMG level and the clench line as
// in 'T' (ADC counts, when the packet is made); then HL_G_SAMPLES raw readings (u16, 12-bit ADC,
// 500 Hz, the control interrupt's samples).
#define HL_G_SAMPLES 20
#define HL_EMG_BYTES (1 + 4 + HL_G_SAMPLES * 2)  // 45

// ---- 'M' text ---------------------------------------------------------------------------------
#define HL_TEXT_MAX 100  // text bytes per packet

// ---- 'R' mailbox ------------------------------------------------------------------------------
#define HL_MAILBOX_BYTES 32  // the ESP32's whole I2C transmit FIFO
#define HL_R_FLAGS 1
#define HL_R_SEQ 2
#define HL_R_PERIOD 3
#define HL_R_STREAMS 4
#define HL_R_LEN 5
#define HL_R_TEXT 6
#define HL_CMD_CHUNK (HL_MAILBOX_BYTES - HL_R_TEXT - 1)  // 25
enum { HL_PHONE = 1, HL_CMD = 2, HL_MORE = 4 };
enum { HL_ST_VOICE = 1, HL_ST_SPECTRO = 2, HL_ST_FIELD = 4, HL_ST_EMG = 8 };

// ---- 'E' the ESP32's status (Bluetooth only) --------------------------------------------------
#define HL_E_FLAGS 0   // u8 HL_E_TEENSY: the Teensy polled in the last 2 s
#define HL_E_QUEUED 1  // u8 command lines waiting for the Teensy
#define HL_E_BAD 2     // u16 I2C packets rejected (crc, length)
#define HL_E_FRAMES 4  // u16 e-ink frames shown
#define HL_E_MS 6      // u32 ESP32 uptime, ms
#define HL_E_MTU 10    // u16 the connection's ATT MTU (a notification carries up to MTU - 3 bytes)
#define HL_STATUS_BYTES 12
enum { HL_E_TEENSY = 1 };

static inline void hl_put16(uint8_t *p, int32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static inline void hl_put32(uint8_t *p, uint32_t v) {
  hl_put16(p, (int32_t)(v & 0xFFFF));
  hl_put16(p + 2, (int32_t)(v >> 16));
}
static inline uint16_t hl_get16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

// Clamped to the field's range, so an odd reading doesn't wrap around.
static inline int32_t hl_clamp(long v, long lo, long hi) { return (int32_t)(v < lo ? lo : v > hi ? hi : v); }
