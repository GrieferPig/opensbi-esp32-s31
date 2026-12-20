/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2019 Western Digital Corporation or its affiliates.
 * Modified for ESP32-S31 Flash XIP or U-Boot SPL + split writable data.
 *
 * Authors:
 *   Anup Patel <anup.patel@wdc.com>
 */

	ASSERT(FW_TEXT_START == 0x40220000 || FW_TEXT_START == 0x4000e400 ||
	       FW_TEXT_START == 0x2F000000,
		"FW_TEXT_START must be a supported ESP32-S31 XIP/SPL load base")
	ASSERT((FW_TEXT_START == 0x40220000 && FW_RW_START == 0x50FF0000) ||
	       (FW_TEXT_START == 0x4000e400 && (FW_RW_START == 0x2F000000 || FW_RW_START == 0x2F00F000)) ||
	       (FW_TEXT_START == 0x2F000000 && FW_RW_START == 0x2F021000),
		"FW_RW_START must match the selected ESP32-S31 boot layout")


	. = FW_TEXT_START;
	/* Don't add any section between FW_TEXT_START and _fw_start */
	PROVIDE(_fw_start = .);

#if FW_TEXT_START == 0x4000e400
	/* The S31 FIT places the raw binary at this 64-byte-aligned base.
	 * objcopy omits a gap before the first loadable section, so aligning
	 * .text upward silently relocates PC-relative SRAM addresses. */
#else
	. = ALIGN(0x1000); /* Need this to create proper sections */
#endif

	/* Beginning of the code section */

	.text :
 	{
		PROVIDE(_text_start = .);
		*(.entry)
		*(.text)
		*(.text.*)
		. = ALIGN(8);
		PROVIDE(_text_end = .);
	}
	ASSERT(_start == FW_TEXT_START,
	       "ESP32-S31 raw firmware entry must equal its FIT load address")

	/* End of the code sections */

	. = ALIGN(0x1000); /* Ensure next section is page aligned */

	/* Beginning of the read-only data sections */

	PROVIDE(_rodata_start = .);

	.rodata :
	{
		*(.rodata .rodata.*)
		. = ALIGN(8);
	}

	.dynsym :
	{
		*(.dynsym)
	}

	. = ALIGN(0x1000); /* Ensure next section is page aligned */

	.rela.dyn : {
		PROVIDE(__rela_dyn_start = .);
		*(.rela*)
		PROVIDE(__rela_dyn_end = .);
	}

	PROVIDE(_rodata_end = .);

	/* End of the read-only data sections */

	/*
	 * Image-resident data (LMA) is copied to reserved writable RAM (VMA).
	 * LMA is placed immediately after .rela.dyn so the binary
	 * layout stays contiguous (objcopy won't insert a gap).
	 */
	PROVIDE(__data_flash_start = ADDR(.rela.dyn) + SIZEOF(.rela.dyn));

	. = FW_RW_START;                  /* switch to reserved writable VMA */

	PROVIDE(_fw_rw_start = .);

	/* Beginning of the read-write data sections */

	.data : AT(__data_flash_start)
	{
		PROVIDE(_data_start = .);

		*(.sdata)
		*(.sdata.*)
		*(.data)
		*(.data.*)
		*(.readmostly.data)
		*(*.data)
		. = ALIGN(8);

		PROVIDE(_data_end = .);
	}
	ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ADDR(.data) ||
	       ADDR(.data) + SIZEOF(.data) <= LOADADDR(.data),
	       "ESP32-S31 OpenSBI .data relocation source overlaps destination")

	/* Both regions are covered by the same SRAM protection. Keeping
	 * initialized and zeroed state adjacent saves a whole padding page
	 * once RAM-resident flash code grows beyond the first page.
	 */
	. = ALIGN(64);

	.bss (NOLOAD) :
	{
		PROVIDE(_bss_start = .);
		*(.sbss)
		*(.sbss.*)
		*(.bss)
		*(.bss.*)
		. = ALIGN(8);
		PROVIDE(_bss_end = .);
	}

	/* End of the read-write data sections */

	. = ALIGN(0x1000); /* Need this to create proper sections */

	PROVIDE(_fw_end = .);
	/* Runtime layout after _fw_end is two 4-KiB hart stacks followed by the
	 * 16-KiB heap selected in the U-Boot control DT. */
	ASSERT(_fw_end <= FW_RW_START + 0x3000,
	       "ESP32-S31 OpenSBI image must leave room for stacks and heap")
