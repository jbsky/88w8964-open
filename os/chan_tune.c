/* chan_tune.c - setting of a channel and its fine tuning */
#include "map.h"
#include "firmware.h"
#include "../named/named.h"
#include "chan_common.h"

/* ---- 0x8A00 and 0x8B4C */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x44F50, 16 B: table family 1..4 by the low nibble of ctx+0x54 */
const uint8_t class_tab_44f50[16] NAMED(0x44F50) = {
	0x00, 0x01, 0x01, 0x02, 0x01, 0x02, 0x02, 0x03, 0x01, 0x02, 0x02, 0x03, 0x02, 0x03, 0x03, 0x04
};

#define CLASS_TAB 0x44F50u	/* byte per low nibble of ctx+0x54: table family 1..4 (0 = none) */
#define OUT_REGS (RADIO_REGS + 0x1428)	/* four result words, 0x5428 / 0x542C / 0x5430 / 0x5434 */

/* (index, value) halfword pairs of the register tables: [ctx key][family - 1] */
static const uint32_t reg_lists[2][4] = {
	{LIST_CLASS1_2GHZ, LIST_CLASS2_2GHZ, LIST_CLASS3_2GHZ, LIST_CLASS4_2GHZ},
	{LIST_CLASS1_5GHZ, LIST_CLASS2_5GHZ, LIST_CLASS3_5GHZ, LIST_CLASS4_5GHZ},
};

/* stock 0x8A00 (ctx).  Loads the register table of the context: the family comes from the low nibble of the byte ctx+0x54 through the byte table 0x44F50, the list
 * from the word ctx+0xE8 (0 or 1); when the flag RADIO_IO+0xC is set, each (index, value) halfword pair writes the word at RADIO_REGS + 4 * index, up to the pair
 * (0xFF, 0xFF).  Then the stock 0x12E64 fills four bytes from the context; when it succeeds and the flag is set, they go to the words 0xA0005428 .. 0xA0005434
 * (bytes 1, 2, 3, 0).  Returns 1. */
uint32_t os_cal_regs(uint32_t ctx)
{
	uint32_t fam = R8(CLASS_TAB + (R8(ctx + DEV_RX_ANTENNAS) & 0xF));
	uint32_t key = R32(ctx + DEV_BAND);
	uint8_t out[4];

	if (fam >= 1 && fam <= 4 && key <= 1 && R32(IO_WRITE_ON) != 0) {
		uint32_t p = reg_lists[key][fam - 1];

		for (;;) {
			uint32_t idx = R16(p), val = R16(p + 2);

			p += 4;
			if (idx == 0xFF && val == 0xFF)
				break;
			R32(REG_BASE + 4 * idx) = val;
		}
	}
	if (os_phase_interp(ctx, (uint32_t)(uintptr_t)out) != 0 && R32(IO_WRITE_ON) != 0) {
		R32(OUT_REGS) = out[1];
		R32(OUT_REGS + 4) = out[2];
		R32(OUT_REGS + 8) = out[3];
		R32(OUT_REGS + 12) = out[0];
	}
	return 1;
}

uint32_t os_chan_map_index(int32_t x, uint32_t a, uint32_t m, uint32_t f);
uint32_t os_gain_setup(uint32_t p);
uint32_t os_gain_set(uint32_t p, uint32_t k);
uint32_t os_reg_read(uint32_t a);
uint32_t os_bank_prog(const uint32_t *p);
void os_bank_tab_service(const uint8_t *p);
uint32_t os_bank_tab_rows(uint32_t p);
uint32_t os_bank_tab_passes(uint32_t p);
uint32_t os_reg_cfg(const uint8_t *p);
uint32_t os_visit_none(void);
uint32_t os_power_codes_channel(void);
uint32_t os_delay(uint32_t n);
uint32_t os_cal_all(void);
uint32_t os_radio_cal(uint32_t p);

/* fields of the radio context */

/* flags RADIO_IO: +0xC the register file is written, +0x10 the words are merged with the old content, +0x14 / +0x18 / +0x1C options */

#define DUMP_RES 0x59130u	/* four words: the registers 0xA0A .. 0xD0A read at the end */

static inline uint32_t chain_reg(uint32_t c, uint32_t off)
{
	return 0xA00 + (c << 8) + off;
}

/* register file word merged and written: (old & keep) | set, the old content being 0 unless IO_READ_ON; written only when IO_WRITE_ON */
static inline void soft_rmw(uint32_t addr, uint32_t keep, uint32_t set)
{
	uint32_t v = 0;

	if (R32(IO_READ_ON) != 0)
		v = R32(addr) & 0xFF;
	v = (v & keep) | set;
	if (R32(IO_WRITE_ON) != 0)
		R32(addr) = v;
}

static inline void hook(uint32_t ctx, uint32_t off)
{
	((uint32_t (*)(uint32_t))R32(ctx + off))(ctx);
}

static inline void mmio_rmw(uint32_t addr, uint32_t keep, uint32_t set)
{
	R32(addr) = (R32(addr) & keep) | set;
}

/* the frequency used to select the tables: the word DEV_FREQUENCY, else read from the table of the channel map index idx */
static uint32_t table_freq(uint32_t ctx, uint32_t idx)
{
	if (R32(ctx + DEV_FREQUENCY) != 0)
		return R32(ctx + DEV_FREQUENCY);
	if (R32(ctx + DEV_BAND) == 0)
		return R16(CHAN2_FREQUENCIES + 2 * idx);
	return R16(CHAN5_FREQUENCIES + 2 * R8(CHAN5_NUMBERS + idx));
}

/* the register tables of the revision of the chip, then the gain setup, two hooks and, from the revision 2 on, bit 7 of 0xA0005600 */
static void load_chain_tables(uint32_t ctx, uint32_t idx)
{
	load_pairs(LIST_START);
	if (R16(ctx + DEV_REVISION) == 0) {
		load_pairs(LIST_START_REV0);
		if (R32(IO_WRITE_ON) != 0)
			R32(RADIO_REGS + 0xE00) = 0x39;
	} else if (R16(ctx + DEV_REVISION) == 2) {
		load_pairs(LIST_START_REV2);
	}
	os_gain_setup(ctx);
	os_gain_set(ctx, idx);
	hook(ctx, DEV_HOOK(CAL_1));
	hook(ctx, DEV_HOOK(CAL_2));
	if (R16(ctx + DEV_REVISION) >= 2)
		soft_rmw(RADIO_REGS + 0x1600, ~0u, 0x80);
	if (R32(CAL_USABLE) == 0) {
		hook(ctx, DEV_HOOK(104));
		hook(ctx, DEV_HOOK(108));
	}
	mmio_rmw(PLL_REGS + 0x10, ~0x3FC00u, 0x2E800);
	mmio_rmw(PLL_REGS + 0xE0, ~0xFu, 0xE);
	if (R32(ctx + DEV_RADAR) != 0)
		hook(ctx, DEV_HOOK(RADAR));
	hook(ctx, DEV_HOOK(10C));
}

/* five bytes of the tuning table row -> registers 0xA79 .. 0xA7D; the row is by frequency when given, else by the channel index idx */
static void write_tuning(uint32_t ctx, uint32_t idx)
{
	uint32_t row, k;

	if (R32(ctx + DEV_FREQUENCY) != 0) {
		row = TUNING_2GHZ + 0x19;
	} else if (R32(ctx + DEV_BAND) == 0) {
		row = TUNING_2GHZ + 5 * (idx >= 0xE ? 5 : idx);
	} else {
		if (R32(ctx + DEV_BAND) == 1 && R8(CHAN5_NUMBERS + idx) >= 0x74)
			idx = 0;
		row = TUNING_5GHZ + 5 * R8(CHAN5_NUMBERS + idx);
	}
	for (k = 0; k < 5; k++)
		os_reg_write(0xA79 + k, R8(row + k));
	os_reg_list_play((const uint16_t *)(R16(ctx + DEV_REVISION) >= 3 ? LIST_TUNE_REV3 : LIST_TUNE));
}

/* the front-end: antenna nibble into 0xA00041FC and 0x1102, two hooks, the table of the revision of the chip, bit 0 of the eight 0x3x87 / 0x3x93 registers cleared, HOOK_BANK */
static void front_end(uint32_t ctx)
{
	uint32_t ant = R32(ctx + DEV_RX_ANTENNAS) & 0xF, k;

	soft_rmw(RADIO_REGS + 0x1FC, ~0xF0u, ant << 4);
	reg_rmw(0x1102, ~0xFu, ant);
	hook(ctx, DEV_HOOK(CAL_3));
	hook(ctx, DEV_HOOK(CAL_4));
	os_reg_list_play((const uint16_t *)(R16(ctx + DEV_REVISION) == 0 ? LIST_FRONT_REV0 : LIST_FRONT));
	if (R8(CAL_BLOB_TYPE) != 0)
		os_power_codes_channel();
	for (k = 0; k < 4; k++)
		reg_rmw(0x3187 + (k << 8), ~1u, 0);
	for (k = 0; k < 4; k++)
		reg_rmw(0x3193 + (k << 8), ~1u, 0);
	hook(ctx, DEV_HOOK(BANK));
	if (R16(ctx + DEV_REVISION) > 1) {
		os_bank_prog((const uint32_t *)ctx);
		os_bank_tab_service((const uint8_t *)ctx);
		os_bank_tab_rows(ctx);
		os_bank_tab_passes(ctx);
	}
	reg_rmw(0xA1C, ~0u, 0x80);
	reg_rmw(0xA1C, ~0x80u, 0);
}

/* the four chains calibrated through their registers 0xx0E / 0xx0B / 0xx03 (bit 6 of 0x0E and bit 7 of 0x0B handshakes, bit 3 of 0x03 as the gate) */
static void chain_handshake(void)
{
	uint32_t c;

	for (c = 0; c < 4; c++)
		wait_set(chain_reg(c, 0xE), 0x40);
	for (c = 0; c < 4; c++)
		wait_set(chain_reg(c, 0xB), 0x80);
	for (c = 0; c < 4; c++)
		reg_rmw(chain_reg(c, 3), ~0u, 8);
	for (c = 0; c < 4; c++)
		reg_rmw(chain_reg(c, 0xE), ~0u, 0x40);
	for (c = 0; c < 4; c++)
		wait_clear(chain_reg(c, 0xB), 0x80);
	for (c = 0; c < 4; c++)
		reg_rmw(chain_reg(c, 3), ~8u, 0);
}

/* bit 0 of 0x2188 / 0x218C / 0x218E follows bit 0 of the antenna mask (revisions 0 and 1) */
static void single_chain_ant(uint32_t ctx)
{
	static const uint16_t regs[3] = {0x2188, 0x218C, 0x218E};
	uint32_t k;
	uint32_t on = R8(ctx + DEV_RX_ANTENNAS) & 1;

	for (k = 0; k < 3; k++) {
		if (on)
			reg_rmw(regs[k], ~0u, 1);
		else
			reg_rmw(regs[k], ~1u, 0);
	}
}

/* the band-dependent tail of the setup: the clock and bus words of REG_CTRL_BAND / 0x9000B0E4.., hook 0x134, the four 0xx0A registers saved at 0x59130 */
static void band_tail(uint32_t ctx, uint32_t sl)
{
	uint32_t c, w;

	mmio_rmw(REG_CTRL_BAND, ~0xC000u, 0);
	w = R32(REG_CTRL_BAND);
	if (sl != 0) {
		R32(REG_CTRL_BAND) = w | 0x4000;
		R32(PLL_REGS + 0xE4) = 0x09090009;
		R32(PLL_REGS + 0xE8) = 0x02020209;
		R32(PLL_REGS + 0xEC) = 0x00020909;
		R32(SYS_REGS + 0xD4) = 0x496;
	} else {
		R32(REG_CTRL_BAND) = w | 0x8000;
		R32(PLL_REGS + 0xE4) = 0x05050005;
		R32(PLL_REGS + 0xE8) = 0x02020205;
		R32(PLL_REGS + 0xEC) = 0x00020505;
		R32(SYS_REGS + 0xD4) = 0x495;
	}
	mmio_rmw(REG_CTRL_BAND, ~0u, 8);
	hook(ctx, DEV_HOOK(CAL_5));
	mmio_rmw(REG_RADIO_CTRL, ~0xC0u, 0);
	mmio_rmw(PLL_REGS + 0x10, ~0x3FC00u, 0);
	mmio_rmw(PLL_REGS + 0xE0, ~0xFFu, 0);
	for (c = 0; c < 4; c++)
		R32(DUMP_RES + 4 * c) = os_reg_read(chain_reg(c, 0xA));
}

/* register tables loaded after the setup, by the object idle state (more of them when idle) */
static void load_idle_tables(void)
{
	if (R32(LISTS_KEPT) == 0)
		return;
	if (os_visit_none() != 0) {
		load_pairs(LIST_KEPT);
		load_pairs(LIST_KEPT_2);
		if (R8(ATTENUATION_ON) & 1)
			load_pairs(LIST_ATTENUATION);
		if (R8(ATTENUATION_ON) & 2)
			load_pairs(LIST_ATTENUATION_2);
	} else {
		load_pairs(LIST_KEPT);
		load_pairs(LIST_KEPT_2);
	}
}

/* bits 12 / 13 of REG_PINS_IN cleared, those of REG_PINS_OUT set (band 1) or cleared (band 0), for the special board or when BOARD_NO_BAND is set */
static void board_bits(uint32_t ctx)
{
	if (R32(BOARD_NO_BAND) == 0 && R8(ctx + DEV_KIND) != 0x91)
		return;
	mmio_rmw(REG_PINS_IN, ~0x1000u, 0);
	mmio_rmw(REG_PINS_IN, ~0x2000u, 0);
	if (R32(ctx + DEV_BAND) != 0) {
		mmio_rmw(REG_PINS_OUT, ~0u, 0x1000);
		mmio_rmw(REG_PINS_OUT, ~0u, 0x2000);
	} else {
		mmio_rmw(REG_PINS_OUT, ~0x1000u, 0);
		mmio_rmw(REG_PINS_OUT, ~0x2000u, 0);
	}
}

/* stock 0x8B4C (ctx).  Programs the radio of the context for its channel / frequency: the channel is picked (and the band set from the frequency), the register file is
 * pulsed, the channel map and the tables of the revision of the chip are loaded (IO_WRITE_ON), the hooks of the context run, the synthesizer is set from the
 * register 0x75 (tuning rows
 * and band lists when its bit 0 is set, else the divider of the frequency), the front end and the chain handshakes follow, then 0x8A00, the band tail, 0x14D40, the idle
 * tables and the board bits.  Mode 2 / 3 is stored at ctx+0xEC from the flags RADIO_IO+0x1C / +0x18.  Returns 1. */
uint32_t os_chan_setup(uint32_t ctx)
{
	uint32_t chan, idx, freq, v75, sl, fp, c;

	chan = pick_channel(ctx);
	sl = R32(ctx + DEV_BAND);
	fp = R32(ctx + DEV_WIDTH);
	mmio_rmw(REG_RADIO_CTRL_2, ~3u, 0);
	mmio_rmw(REG_RADIO_CTRL, ~0u, 0xC0);
	soft_rmw(RADIO_REGS + 0x8, ~0u, 1);
	os_delay(1);
	soft_rmw(RADIO_REGS + 0x8, ~1u, 0);
	os_delay(1);
	idx = os_chan_map_index(chan, sl, fp, R32(ctx + DEV_SECOND_ABOVE));
	freq = table_freq(ctx, idx);
	load_chain_tables(ctx, idx);
	v75 = os_reg_read(0x75);
	if (v75 & 1) {
		os_reg_write(0x78, freq_step(freq));
		write_tuning(ctx, idx);
		load_band_lists(ctx, sl, fp, freq);
	} else {
		write_divider(ctx, freq);
	}
	front_end(ctx);
	if (!(v75 & 1))
		chain_handshake();
	if (R16(ctx + DEV_REVISION) <= 1)
		single_chain_ant(ctx);
	os_reg_cfg((const uint8_t *)ctx);
	os_cal_regs(ctx);
	for (c = 0; c < 4; c++)
		wait_set(chain_reg(c, 0xE), 1);
	band_tail(ctx, sl);
	os_delay(1);
	os_cal_all();
	if (os_visit_none() != 0 && R16(ctx + DEV_REVISION) <= 1)
		os_radio_cal(ctx);
	load_idle_tables();
	board_bits(ctx);
	if (R32(WIDTH_10) != 0)
		R32(ctx + DEV_WIDTH) = 2;
	else if (R32(WIDTH_5) != 0)
		R32(ctx + DEV_WIDTH) = 3;
	return 1;
}

/* ---- the direct radio retune 0x9A68 */

/* fields of the radio context */


/* call the hook_direct at ctx + off: the stock passes the context in r0 and the function itself in r1; the other argument registers are leftovers */
static inline void hook_direct(uint32_t ctx, uint32_t off)
{
	register uint32_t a0 asm("r0") = ctx;
	register uint32_t a1 asm("r1") = R32(ctx + off);

	asm volatile("blx %1" : "+r"(a0), "+r"(a1) : : "r2", "r3", "r12", "lr", "memory", "cc");
}

/* bit 0 of the registers 0x3187 / 0x3193 + 0x100 * chain cleared, the eight of them */
static void clear_chain_bits(void)
{
	uint32_t k;

	for (k = 0; k < 4; k++)
		reg_rmw(0x3187 + (k << 8), ~1u, 0);
	for (k = 0; k < 4; k++)
		reg_rmw(0x3193 + (k << 8), ~1u, 0);
}

/* bits 12 / 13 of REG_PINS_OUT set (band 1) or cleared (band 0), for the special board or when IDLE_FLAG is set */
static void board_bits_direct(uint32_t ctx)
{
	uint32_t v;

	if (R32(BOARD_NO_BAND) == 0 && R8(ctx + DEV_KIND) != 0x91)
		return;
	v = R32(REG_PINS_OUT);
	if (R32(ctx + DEV_BAND) != 0) {
		R32(REG_PINS_OUT) = v | 0x1000;
		R32(REG_PINS_OUT) = R32(REG_PINS_OUT) | 0x2000;
	} else {
		R32(REG_PINS_OUT) = v & ~0x1000u;
		R32(REG_PINS_OUT) = R32(REG_PINS_OUT) & ~0x2000u;
	}
}

/* stock 0x9A68 (ctx).  Programs the radio of the context for its channel / frequency, directly (no register file pulse): the channel is picked (and the band set from
 * the frequency) and mapped, the register pairs of the chain table are loaded (IO_WRITE_ON), the gain is set, the hooks 0x124 / 0x12C run, then the bank tables (when
 * CAL_USABLE is nonzero and there are several chains) or the hooks 0x104 / 0x108, the config 0x1B174 and the hook_direct 0x10C.  The synthesizer divider, the ladder step
 * (register 0x78), the tuning row and the band / mode lists follow, then the hooks 0x130 / 0x128, the list of the revision of the chip, the bit 0 of the eight
 * 0x3x87 / 0x3x93
 * registers cleared and 0x14D40.  The board bits and the mode (2 / 3 from the flags RADIO_IO+0x1C / +0x18) are stored last.  Returns 1. */
uint32_t os_chan_tune(uint32_t ctx)
{
	uint32_t chan, idx, freq, sl, fp;

	chan = pick_channel(ctx);
	sl = R32(ctx + DEV_BAND);
	fp = R32(ctx + DEV_WIDTH);
	idx = os_chan_map_index(chan, sl, fp, R32(ctx + DEV_SECOND_ABOVE));
	freq = table_freq(ctx, idx);
	load_pairs(LIST_START);
	os_gain_setup(ctx);
	os_gain_set(ctx, idx);
	hook_direct(ctx, DEV_HOOK(CAL_1));
	hook_direct(ctx, DEV_HOOK(CAL_2));
	if (R32(CAL_USABLE) == 0) {
		hook_direct(ctx, DEV_HOOK(104));
		hook_direct(ctx, DEV_HOOK(108));
	} else if (R16(ctx + DEV_REVISION) > 1) {
		os_bank_prog((const uint32_t *)ctx);
		os_bank_tab_service((const uint8_t *)ctx);
		os_bank_tab_rows(ctx);
		os_bank_tab_passes(ctx);
	}
	os_reg_cfg((const uint8_t *)ctx);
	hook_direct(ctx, DEV_HOOK(10C));
	write_divider(ctx, freq);
	os_reg_write(0x78, freq_step(freq));
	write_tuning(ctx, idx);
	load_band_lists(ctx, sl, fp, freq);
	hook_direct(ctx, DEV_HOOK(CAL_3));
	hook_direct(ctx, DEV_HOOK(CAL_4));
	os_reg_list_play((const uint16_t *)(R16(ctx + DEV_REVISION) == 0 ? LIST_FRONT_REV0 : LIST_FRONT));
	clear_chain_bits();
	os_cal_all();
	board_bits_direct(ctx);
	if (R32(WIDTH_10) != 0)
		R32(ctx + DEV_WIDTH) = 2;
	else if (R32(WIDTH_5) != 0)
		R32(ctx + DEV_WIDTH) = 3;
	return 1;
}

