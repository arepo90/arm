/* Teensy 4.1 (i.MX RT1062) memory layout, as the Teensy core's imxrt1062_t41.ld:
 *   flash   the boot header, then everything as loaded at reset
 *   ITCM    all code (copied from flash at reset; runs at full speed, and keeps running while the
 *           flash is being written: eeprom.c)
 *   DTCM    data, constants (the voice network's weights), bss, stack
 *   OCRAM   (RAM2) DMA buffers and the heap (newlib's printf/strtof use a little)
 * The FlexRAM split between ITCM and DTCM is computed here from the code size (32 KB banks). */

MEMORY
{
	ITCM (rx):  ORIGIN = 0x00000000, LENGTH = 512K
	DTCM (rw):  ORIGIN = 0x20000000, LENGTH = 512K
	RAM (rw):   ORIGIN = 0x20200000, LENGTH = 512K
	FLASH (rx): ORIGIN = 0x60000000, LENGTH = 7936K   /* the last 256 KB: EEPROM emulation, restore program */
}

ENTRY(ImageVectorTable)

SECTIONS
{
	/* What the boot ROM reads: FlexSPI flash configuration at 0, the image vector table at 4 KB. */
	.text.headers : {
		KEEP(*(.flashconfig))
		FILL(0xFF)
		. = ORIGIN(FLASH) + 0x1000;
		KEEP(*(.ivt))
		KEEP(*(.bootdata))
		. = ALIGN(1024);
	} > FLASH

	/* Runs from flash: the reset handler, before ITCM is loaded. */
	.text.code : {
		KEEP(*(.startup))
		*(.flashmem*)
		. = ALIGN(4);
	} > FLASH

	.text.progmem : {
		*(.progmem*)
		. = ALIGN(4);
	} > FLASH

	.text.itcm : {
		. = . + 32; /* the MPU traps NULL pointer dereferences here */
		*(.text*)
		. = ALIGN(16);
	} > ITCM AT> FLASH

	.ARM.exidx : {
		*(.ARM.exidx* .ARM.extab.text*)
	} > ITCM AT> FLASH

	.data : {
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.rodata*)))
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.data*)))
	} > DTCM AT> FLASH

	.bss ALIGN(4) : {
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(.bss*)))
		*(SORT_BY_ALIGNMENT(SORT_BY_NAME(COMMON)))
		. = ALIGN(32);
		. = . + 32; /* the MPU traps a stack overflow here */
	} > DTCM

	.bss.dma (NOLOAD) : {
		*(.dmabuffers)
		. = ALIGN(32);
	} > RAM

	/* Placeholder the boot ROM expects for a signed image (HAB); unused. */
	.text.csf : {
		FILL(0xFF)
		. = ALIGN(1024);
		KEEP(*(.csf))
		__text_csf_end = .;
	} > FLASH

	_stext = ADDR(.text.itcm);
	_etext = ADDR(.text.itcm) + SIZEOF(.text.itcm) + SIZEOF(.ARM.exidx);
	_stextload = LOADADDR(.text.itcm);

	_sdata = ADDR(.data);
	_edata = ADDR(.data) + SIZEOF(.data);
	_sdataload = LOADADDR(.data);

	_sbss = ADDR(.bss);
	_ebss = ADDR(.bss) + SIZEOF(.bss);

	_heap_start = ADDR(.bss.dma) + SIZEOF(.bss.dma);
	_heap_end = ORIGIN(RAM) + LENGTH(RAM) - 64;  /* the last 64 bytes: startup.c's crash record */

	/* FlexRAM: 16 banks of 32 KB, each ITCM (3) or DTCM (2); ITCM takes what the code needs. */
	_itcm_block_count = (SIZEOF(.text.itcm) + SIZEOF(.ARM.exidx) + 0x7FFF) >> 15;
	_flexram_bank_config = 0xAAAAAAAA | ((1 << (_itcm_block_count * 2)) - 1);
	_estack = ORIGIN(DTCM) + ((16 - _itcm_block_count) << 15);

	_flashimagelen = __text_csf_end - ORIGIN(FLASH);

	.debug_info     0 : { *(.debug_info) }
	.debug_abbrev   0 : { *(.debug_abbrev) }
	.debug_line     0 : { *(.debug_line) }
	.debug_frame    0 : { *(.debug_frame) }
	.debug_str      0 : { *(.debug_str) }
	.debug_loc      0 : { *(.debug_loc) }
}
