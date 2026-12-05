// USB device: one CDC ACM serial port (the Arduino build's Serial), as VID 16C0 / PID 0483 so
// the PC sees the same "Teensyduino Serial" port. Setting the port to 134 baud reboots into the
// bootloader (what teensy_reboot and the Arduino tools do before uploading).
#pragma once

#include <stdbool.h>

void usb_init(void);
bool usb_configured(void);  // enumerated by a host
bool usb_serial_connected(void);  // configured and a program has the port open (DTR): Serial's bool

int usb_serial_available(void);  // bytes received, not read yet
int usb_serial_read(void);       // the next byte, or -1

int usb_serial_write_room(void);  // bytes write() takes right now without waiting (availableForWrite)
int usb_serial_write(const void *data, int n);  // queues what fits; returns how much
void usb_serial_flush(void);  // waits until everything queued has gone to the host
