/* tables.c - the tables of handlers of the firmware, at the address the C reads them from, filled with the open functions (graft.py places
 * them: "place" of tools/steps.json).  Where the stock has an empty function (some forty `bx lr`), the entry is os_nop. */
#include "../named/named.h"

/* only their addresses count here */
extern char os_cmd_bank_flag[];
extern char os_blk_note[];
extern char os_bss_start[];
extern char os_cmd_byte4[];
extern char os_cmd_stats_on[];
extern char os_cfg_mac_addr[];
extern char os_cmd_attenuation[];
extern char os_spectral_setup[];
extern char os_cmd_firmware_info[];
extern char os_cmd_counters[];
extern char os_channel_note[];
extern char os_cmd_ht_caps[];
extern char os_cmd_spectral_center[];
extern char os_edca_start[];
extern char os_cmd_region[];
extern char os_cmd_region_2[];
extern char os_cmd_download_end[];
extern char os_dbg_access[];
extern char os_cmd_power_defaults[];
extern char os_flag_clear[];
extern char os_cmd_radio_again[];
extern char os_init[];
extern char os_cmd_clock_read[];
extern char os_mac_soft[];
extern char os_cmd_slot_preamble[];
extern char os_cmd_trace_block[];
extern char os_cmd_download_part[];
extern char os_region_read[];
extern char os_measure_report[];
extern char os_cmd_stat_diff[];
extern char os_sys_irq[];
extern char os_tick[];
extern char os_cmd_timing[];
extern char os_measure_ask[];
extern char os_word4_clear_a[];
extern char os_word4_clear_b[];
extern char os_word8_clear[];
#define FN(f) ((uint32_t)(f))

void os_nop(void)
{
}

/* 0x562C4, 100 B: one handler per command, CMD_TABLE of os/cmd_task.c */
const uint32_t cmd_handlers_562c4[25] NAMED(0x562C4) = {
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_cmd_trace_block),
	FN(os_edca_start), FN(os_dbg_access), FN(os_cmd_firmware_info), FN(os_bss_start),
	FN(os_nop), FN(os_nop), FN(os_channel_note), FN(os_nop),
	FN(os_cmd_stats_on), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_cmd_slot_preamble), FN(os_cmd_clock_read), FN(os_nop), FN(os_cfg_mac_addr),
	FN(os_nop), FN(os_cmd_radio_again), FN(os_cmd_counters), FN(os_cmd_stat_diff),
	FN(os_measure_ask)
};

/* 0x56328, 60 B: the call-backs of the start-up, entry 0 = the ring frame (os/sta_rows.c) */
const uint32_t callbacks_56328[15] NAMED(0x56328) = {
	FN(os_measure_report), 0x03F00000 /* the stock jumps there: nothing answers at that address */, FN(os_nop), FN(os_nop),
	FN(os_cmd_bank_flag), FN(os_cmd_region), FN(os_cmd_timing), FN(os_nop),
	FN(os_nop), FN(os_cmd_spectral_center), FN(os_nop), FN(os_nop),
	FN(os_cmd_region_2), FN(os_region_read), FN(os_cmd_power_defaults)
};

/* 0x56364, 76 B: the handlers of the messages (os/ring.c for the first ones) */
const uint32_t handlers_56364[19] NAMED(0x56364) = {
	FN(os_word4_clear_a), FN(os_word4_clear_b), FN(os_word8_clear), FN(os_blk_note),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_cmd_download_part),
	FN(os_spectral_setup), FN(os_nop), FN(os_init), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_cmd_download_end), FN(os_cmd_ht_caps),
	FN(os_cmd_attenuation), FN(os_cmd_byte4), FN(os_flag_clear)
};

/* 0x44398, 132 B: one handler per interrupt bit (os/irq.c) */
const uint32_t irq_handlers_44398[33] NAMED(0x44398) = {
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_nop), FN(os_sys_irq),
	FN(os_nop), FN(os_nop), FN(os_tick), FN(os_nop),
	FN(os_nop), FN(os_nop), FN(os_mac_soft), FN(os_nop),
	FN(os_nop)
};
