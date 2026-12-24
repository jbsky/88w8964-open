/* named/text.c - strings read by several files of the original firmware, kept as they are.
 * Each table sits at its stock address (section .named.<addr>), written by tools/named.py --inject. */
#include "named.h"


/* 0xC33C, 12 B: name given by os_radio_gate, os_radio_timer_mode */
const char s_thermal_cal_c33c[12] NAMED(0xC33C) = "thermal_cal";

/* 0xD480947C, 12 B: the name of the information block the memory pool is asked for (os/mu.c) */
const char s_mug_fwinfo_d480947c[12] NAMED(0xD480947C) = "mug_fwinfo";

/* 0xD480B8CC, 12 B: the name mug_tx_flags, named by 0xD480BB34 */
const uint8_t name_d480b8cc[12] NAMED(0xD480B8CC) = {
	0x6D, 0x75, 0x67, 0x5F, 0x74, 0x78, 0x5F, 0x66, 0x6C, 0x61, 0x67, 0x73
};
