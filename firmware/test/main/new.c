// src/main.c on the rig, with the drivers' interfaces (src/*.h) faked on it.
#define main firmware_main
#include "main.c"  // a copy of src/main.c (Makefile)
#undef main

void servo_bus_init(void) {}

void servo_send(const uint8_t *data, int n) {
  uint8_t reply[64];
  int m;
  rig_servo_packet(data, n, reply, &m);
}

int servo_read(uint8_t id, uint8_t reg, uint8_t *data, int n) { return rig_servo_read(id, reg, data, n); }

int servo_read_byte(uint8_t id, uint8_t reg) {
  uint8_t b;
  return rig_servo_read(id, reg, &b, 1) == 1 ? b : -1;
}

int servo_read_word(uint8_t id, uint8_t reg) {
  uint8_t b[2];
  return rig_servo_read(id, reg, b, 2) == 2 ? b[0] | b[1] << 8 : -1;
}

int servo_write(uint8_t id, uint8_t reg, const uint8_t *data, int n, bool ack) {
  return rig_servo_write(id, reg, data, n, ack);
}
int servo_write_byte(uint8_t id, uint8_t reg, uint8_t value, bool ack) { return servo_write(id, reg, &value, 1, ack); }
int servo_write_word(uint8_t id, uint8_t reg, uint16_t value, bool ack) {
  const uint8_t b[2] = {value & 0xFF, value >> 8};
  return servo_write(id, reg, b, 2, ack);
}

void servo_sync_write(const uint8_t *ids, int count, uint8_t reg, const uint8_t *data, int len) {
  uint8_t p[64] = {0xFF, 0xFF, 0xFE, (len + 1) * count + 4, 0x83, reg, len};
  int n = 7;
  for (int i = 0; i < count; ++i) {
    p[n++] = ids[i];
    for (int k = 0; k < len; ++k) p[n++] = data[i * len + k];
  }
  uint8_t sum = 0;
  for (int i = 2; i < n; ++i) sum += p[i];
  p[n++] = ~sum;
  rig_bus_check();
  servo_send(p, n);
}

void i2c_init(int bus, uint32_t hz) { (void)bus, (void)hz; }
int i2c_write(int bus, uint8_t addr, const uint8_t *data, int n, bool stop) {
  return rig_i2c_write(bus, addr, data, n, stop);
}
int i2c_read(int bus, uint8_t addr, uint8_t *data, int n) { return rig_i2c_read(bus, addr, data, n); }

void usb_init(void) {}
bool usb_serial_connected(void) { return rig_usb_connected(); }
int usb_serial_available(void) { return rig_usb_available(); }
int usb_serial_read(void) { return rig_usb_read(); }
int usb_serial_write_room(void) { return rig_usb_room(); }
int usb_serial_write(const void *data, int n) {
  rig_usb_write(data, n);
  return n;
}
void usb_serial_flush(void) {}

void eeprom_read(uint32_t addr, void *data, uint32_t n) { memcpy(data, rig_eeprom() + addr, n); }
void eeprom_write(uint32_t addr, const void *data, uint32_t n) { memcpy(rig_eeprom() + addr, data, n); }

void adc_init(void) {}
uint16_t adc_read(uint8_t channel) { return channel == ADC_PIN38 ? rig_adc() : 0; }

static uint64_t audio_taken;
void audio_init(void) { audio_taken = rig_us * 48000 / 1000000 / 128; }
int audio_read(int16_t left[AUDIO_BLOCK], int16_t right[AUDIO_BLOCK]) {
  if (!rig_audio_due(audio_taken)) return 0;
  ++audio_taken;
  memset(left, 0, AUDIO_BLOCK * 2);
  memset(right, 0, AUDIO_BLOCK * 2);
  return 1;
}
uint32_t audio_dropped(void) { return 0; }

static void start(void) {
  servo_bus_init();
  bus_ready = true;
  send_zero_duties();
  setup();
}

int main(int argc, char **argv) {
  rig_run(start, loop, argc > 1 ? atof(argv[1]) : 75);
  return 0;
}
