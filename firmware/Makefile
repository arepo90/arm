# Bare-metal firmware for the hand's Teensy 4.1 (README.md).
#
#   make              build build/brazo.hex
#   make upload       reboot the Teensy into its bootloader and flash it
#   make DEV=1 ...    development build: a fault, or USB not up 5 s after reset, enters the
#                     bootloader instead of resetting (reflash without pressing the button)
#   make APP=test/hw/usb.c [upload]
#                     a hardware test program (test/hw/) instead of src/main.c, in build/usb/
#   make testbed [testbed-upload]
#                     the testbed firmware (testbed/README.md): monitors everything, moves only when told
#   make test         host tests (test/)
#   make clean

# The same compiler as the Arduino build (PlatformIO's), so floating point matches it.
TOOLS ?= $(HOME)/.platformio/packages/toolchain-gccarmnoneeabi-teensy/bin/
CC = $(TOOLS)arm-none-eabi-gcc
OBJCOPY = $(TOOLS)arm-none-eabi-objcopy
SIZE = $(TOOLS)arm-none-eabi-size
LOADER = teensy_loader_cli
REBOOT = $(HOME)/.platformio/packages/tool-teensy/teensy_reboot

DEV ?= 0
APP ?= src/main.c
BUILD ?= $(if $(filter src/main.c,$(APP)),build,build/$(basename $(notdir $(APP))))

SRCS = $(filter-out src/main.c,$(wildcard src/*.c)) $(APP) \
       lib/handctl/handctl.c lib/handin/handin.c lib/kws/kws.c \
       $(wildcard lib/CMSIS-NN/Source/*/*.c)
OBJS = $(SRCS:%.c=$(BUILD)/%.o)

CPU = -mcpu=cortex-m7 -mthumb -mfloat-abi=hard -mfpu=fpv5-d16
# CMSIS_NN_USE_SINGLE_ROUNDING: the int8 rounding ../teensy/scripts/kws/quantize.py reproduces.
CFLAGS = $(CPU) -O2 -std=gnu11 -Wall -ffunction-sections -fdata-sections -MMD -MP \
         -Iinclude -Isrc -Ilib/handctl -Ilib/handin -Ilib/kws -Ilib/CMSIS-NN/Include \
         -DCMSIS_NN_USE_SINGLE_ROUNDING -DDEV=$(DEV)
LDFLAGS = $(CPU) -O2 -nostartfiles -Timxrt1062.ld -Wl,--gc-sections,--relax,--no-warn-rwx-segments \
          -Wl,-Map=$(BUILD)/brazo.map

all: $(BUILD)/brazo.hex

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo CC $<
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/brazo.elf: $(OBJS) imxrt1062.ld
	@echo LD $@
	@$(CC) $(LDFLAGS) $(OBJS) -lm -o $@
	@$(SIZE) $@

$(BUILD)/brazo.hex: $(BUILD)/brazo.elf
	@$(OBJCOPY) -O ihex $< $@

# The DEV flag must rebuild everything that reads it.
$(BUILD)/dev-$(DEV):
	@rm -f $(BUILD)/dev-*; mkdir -p $(BUILD); touch $@
$(OBJS): $(BUILD)/dev-$(DEV)

upload: $(BUILD)/brazo.hex
	-$(REBOOT) -s
	@# The bootloader sometimes refuses the first write right after the reboot: try once more.
	$(LOADER) -mmcu=TEENSY41 -w -s -v $< || (sleep 1 && $(LOADER) -mmcu=TEENSY41 -w -v $<)

testbed:
	$(MAKE) APP=testbed/testbed.c

testbed-upload:
	$(MAKE) APP=testbed/testbed.c upload

test:
	$(MAKE) -C test

clean:
	rm -rf $(BUILD)

.PHONY: all upload testbed testbed-upload test clean
-include $(OBJS:.o=.d)
