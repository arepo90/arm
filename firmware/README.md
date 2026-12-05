# A. Firmware

Bare-metal C for the hand's Teensy 4.1. No Arduino and no HAL: PJRC's register header
(`include/imxrt.h`), a startup file and one short C file per peripheral.

| Path | Content |
| --- | --- |
| `src/` | The application (`main.c`) and the drivers: servo bus, USB serial, I2C, I2S microphone, ADC, EEPROM, display graphics |
| `lib/handctl/` | Control library: impedance position loop with an inner current loop, per finger group; elbow mode |
| `lib/handin/` | Input processing: elbow hall sensor, EMG clench detector |
| `lib/kws/`, `lib/CMSIS-NN/` | Voice pipeline: features, int8 network (weights in `kws_model.h`), wake word |
| `test/` | Host tests (`test/*/`) and hardware test programs (`test/hw/`) |
| `testbed/` | A second firmware and a terminal UI to check the hardware and move a servo by hand |

## Build and upload

Needs PlatformIO's Teensy toolchain (`~/.platformio/packages/toolchain-gccarmnoneeabi-teensy`) and
`teensy_loader_cli`.

```bash
make                # build/brazo.hex
make upload         # reboot the Teensy into its bootloader and flash it
make DEV=1 upload   # development build: a fault drops into the bootloader, no button needed
```

## Host tests

```bash
make -C test/elbow    # elbow mode on a simulated finger with objects
make -C test/emg      # EMG clench detector on a simulated signal
make -C test/eeprom   # EEPROM emulation against the Teensy core's (needs PlatformIO's Teensy core)
```

`test/gfx`, `test/servo` and `test/main` compare this firmware with the earlier Arduino version,
which is not in this repository.
