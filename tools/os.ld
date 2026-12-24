/* os.ld - link script of the open code, one block (tools/link.py), 88W8964.
 * 0xD4812000-0xD4860000: memory that neither the original firmware nor the boot ROM ever writes (measured on a running router). */
MEMORY { DDR (rwx) : ORIGIN = 0xD4812000, LENGTH = 0x4E000 }
SECTIONS {
	.text : { *(.text .text.*) *(.rodata .rodata.*) . = ALIGN(4); } > DDR
	/* no writable state: the variables of the firmware are reached by their address (os/map.h) */
	.data : { *(.data .data.*) }
	.bss  : { *(.bss .bss.*) *(COMMON) }
	/DISCARD/ : { *(.named.*) *(.comment) *(.note*) *(.ARM.attributes) *(.ARM.exidx*) *(.ARM.extab*) *(.eh_frame*) }
}
/* .named.*: constants of the original firmware kept in the os/*.c that reads them, written at their address by tools/named.py */
ASSERT(SIZEOF(.data) == 0, "open code: .data not allowed")
ASSERT(SIZEOF(.bss) == 0, "open code: .bss not allowed")
