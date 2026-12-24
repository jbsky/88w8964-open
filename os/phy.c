/* phy.c - PHY and DSP: set-up and mode */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the region reader 0xD4805D44 */

#define FLG 0xD480BAACu

/* ------------------------------------------------------------------ 0xD4805D44 */
/* stock 0xD4805D44 (p = MRQ): the host reads the memories of the chip (MEMORY_MAP) one after the other, MRQ_BYTES at a time; MRQ_CURSOR says where to go on. Returns 1, or
 * 0 when the cursor is out of the memories: it is then put back to 0. p = 0: the word at the address 0 is cleared, as the stock does.
 * At the start (cursor 0), our own data are added to the list, once, when they are wanted (bit 1 of MRQ_FLAGS, or DEBUG_BLOCK or the trace block in them) and when the
 * host has the room for all the memories and them.
 * Two of the memories are not memories: at 0x70000000 the bytes are those of os_reg_read, at 0x70010000 those of os_bank_read, 16 at a time at most. */
uint32_t os_region_read(uint32_t p)
{
	uint32_t res = 1, r4, sb, ok, t, r6, n, total, i, r7, r5, tbl, base, dst, sl, cnt, src, k, size;
	uint8_t buf[0x10];

	(void)R32(REG_HOST_COMMAND);
	if (p == 0) {
		R32(0) = 0;
		return 0;
	}
	r4 = R32(p + MRQ_CURSOR);
	sb = R32(p + MRQ_BYTES);
	if (r4 == 0) {
		ok = (R8(p + MRQ_FLAGS) & 2) != 0;
		if (!ok) {
			if (R32(DEBUG_OPEN) != 0) {
				t = R32(DEBUG_BLOCK);
				if (t >= 0xD4800000u && t <= BSS_END)
					ok = 1;
			}
			if (!ok) {
				t = R32(R32(TRACE_BLOCK_AT));
				if (!(0xD4800000u > t || t > BSS_END))
					ok = 1;
			}
		}
		if (ok) {
			tbl = R32(MEMORY_MAP);
			r6 = (uint32_t)R16(p + MRQ_ROOM) << 10;
			if (tbl != 0 && r6 != 0 && R32(FLG) == 0) {
				n = R8(tbl + MML_COUNT);
				if ((int32_t)n < 0x14) {
					total = 0;
					for (i = 0; i < n; i++)
						total += R32(tbl + MML_BYTES + 8 * i);
					if (total < r6 && r6 - total >= BSS_END - BSS_BEGIN) {
						R32(FLG) = 1;
						os_log_push(BSS_BEGIN, BSS_END - BSS_BEGIN);
					}
				}
			}
		}
	}
	tbl = R32(MEMORY_MAP);
	r7 = r4 >> 28;
	r5 = r4 & 0x0FFFFFFFu;
	if (tbl == 0 || r7 >= 0x14 || r7 >= R8(tbl + MML_COUNT)) {
		R32(p + MRQ_CURSOR) = 0;
		return 0;
	}
	dst = R32(p + MRQ_TO);
	base = R32(tbl + r7 * 8 + MML_ADDR);
	if (sb != 0) {
		for (;;) {
			size = R32(R32(MEMORY_MAP) + r7 * 8 + MML_BYTES);
			if (r5 > size) {
				r5 = 0;
				res = 0;
				r7 = 0;
				R32(p + MRQ_CURSOR) = 0;
				break;
			}
			sl = size - r5;
			cnt = sb < sl ? sb : sl;
			if (base == 0x70000000u || base == 0x70010000u) {
				if (cnt > 0x10)
					cnt = 0x10;
				for (k = 0; k < cnt; k++) {
					buf[k] = (uint8_t)(base == 0x70000000u ? os_reg_read(r5) : os_bank_read(r5));
					r5++;
				}
				src = (uint32_t)(uintptr_t)buf;
			} else {
				src = base + r5;
				r5 += cnt;
			}
			os_memmove_lib((uint8_t *)(uintptr_t)dst, (const uint8_t *)(uintptr_t)src, cnt);
			sb -= cnt;
			if (sl - cnt == 0) {
				tbl = R32(MEMORY_MAP);
				r7++;
				r5 = 0;
				if (r7 < R8(tbl + MML_COUNT)) {
					base = R32(tbl + r7 * 8 + MML_ADDR);
				} else {
					r7 = 0;
					break;
				}
			}
			dst += cnt;
			if (sb == 0)
				break;
		}
	}
	R32(p + MRQ_CURSOR) = r5 | (r7 << 28);
	return res;
}

/* ------------------------------------------------------------------ 0xD48065FC */
/* stock 0xD48065FC (p = DEV_STATE): the tables of the acknowledgment unit (CAU_FILL_FAILED and the two others count those that do not answer 1), then the
 * times of the 802.11b preambles, by
 * PREAMBLE_SHORT, and four registers of the MAC. Returns 1. */
uint32_t os_phy_init(uint32_t p)
{
	uint32_t r, v;
	typedef uint32_t (*f1_t)(uint32_t);
	uintptr_t fa_os_cau_fill = (uintptr_t)os_cau_fill, fa_os_cau_load = (uintptr_t)os_cau_load;
	uintptr_t fa_os_cau_tab = (uintptr_t)os_cau_tab, fa_os_answer_rates_read = (uintptr_t)os_answer_rates_read;

	r = ((f1_t)fa_os_cau_fill)(R32(p + DEV_WIDTH));
	if (r != 1) {
		r = R32(CAU_FILL_FAILED) + 1;
		R32(CAU_FILL_FAILED) = r;
	}
	r = ((f1_t)fa_os_cau_load)(r);
	if (r != 1) {
		r = R32(CAU_LOAD_FAILED) + 1;
		R32(CAU_LOAD_FAILED) = r;
	}
	r = ((f1_t)fa_os_cau_tab)(r);
	if (r != 1) {
		r = R32(CAU_TAB_FAILED) + 1;
		R32(CAU_TAB_FAILED) = r;
	}
	(void)((f1_t)fa_os_answer_rates_read)(r);
	if (R8(p + 0x29) != 0) {
		v = R32(MAC_REGS + 0x1C8);
		R32(MAC_REGS + 0x1C8) = (v & ~0xFF00u) | 0x7E00;
		v = R32(MAC_REGS + 0x1CC);
		R32(MAC_REGS + 0x1CC) = (v & ~0xFF00u) | 0x6F00;
		v = R32(MAC_REGS + 0x1D0);
		R32(MAC_REGS + 0x1D0) = (v & ~0xFF00u) | 0x6800;
		v = R32(MAC_REGS + 0x1AC);
		R32(MAC_REGS + 0x1AC) = (v & ~0xFFFFu) | 0xB0;
	} else {
		v = R32(MAC_REGS + 0x1C8);
		R32(MAC_REGS + 0x1C8) = (v & ~0xFF00u) | 0xDE00;
		v = R32(MAC_REGS + 0x1CC);
		R32(MAC_REGS + 0x1CC) = (v & ~0xFF00u) | 0xCF00;
		v = R32(MAC_REGS + 0x1D0);
		R32(MAC_REGS + 0x1D0) = (v & ~0xFF00u) | 0xC800;
		v = R32(MAC_REGS + 0x1A8);
		R32(MAC_REGS + 0x1A8) = (v & ~0xFFFFu) | 0x160;
		v = R32(MAC_REGS + 0x1AC);
		R32(MAC_REGS + 0x1AC) = (v & ~0xFFFFu) | 0x110;
	}
	R32(MAC_REGS + 0x190) = 0x40;
	R32(MAC_REGS + 0x2D8) = 0;
	R32(REG_WAIT_2) = 0x64;
	v = R32(REG_CTRL);
	R32(REG_CTRL) = v & ~2u;
	return 1;
}

/* ---- 0xAE68 (applies a PHY mode word to the four receive chains: first time the registers of the block are saved, then the mode fields are written
 * to the chain registers 0x1095 / 0x1096 / 0x1097 and to the control words, with the reset pulse of bit 12 of REG_RADIO_CTRL_3) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x44F60, 74 B: PAIR: 2 bytes by 6-bit field, the values of the registers 0x1096 / 0x1097 */
const uint8_t pair_44f60[74] NAMED(0x44F60) = {
	0x00, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x04, 0x00, 0x05, 0x01, 0x00, 0x01, 0x01,
	0x01, 0x02, 0x01, 0x03, 0x01, 0x04, 0x01, 0x05, 0x02, 0x00, 0x02, 0x01, 0x02, 0x02, 0x02, 0x03,
	0x02, 0x04, 0x02, 0x05, 0x03, 0x00, 0x03, 0x01, 0x03, 0x02, 0x03, 0x03, 0x03, 0x04, 0x03, 0x05,
	0x04, 0x00, 0x04, 0x01, 0x04, 0x02, 0x04, 0x03, 0x04, 0x04, 0x04, 0x05, 0x05, 0x00, 0x05, 0x01,
	0x05, 0x02, 0x05, 0x03, 0x05, 0x04, 0x05, 0x05, 0x05, 0x06
};

uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_delay(uint32_t n);
uint32_t os_tone_save(uint32_t p);

#define BR      (RADIO_REGS + 0x664)
#define BT      (RADIO_REGS + 0x13C)
#define BU      (RADIO_REGS + 0x6B4)
#define BV      (RADIO_REGS + 0x6D0)
#define PAIR    0x44F60                 /* 2 bytes by 6-bit field: the values of the registers 0x1096 / 0x1097 */

/* the byte of a register of the 0xA000xxxx block, or 0 when reads are disabled */
static uint32_t blk_rd(uint32_t on, uint32_t a)
{
	return on ? R32(a) & 0xFF : 0;
}

/* stock 0xAE68 (p = DEV_STATE): the test tone, as m says: bits 0..5 a, 6..11 b, 12..13 q, 14..16 r. Always returns 0x40.
 * The first time, the registers it changes are kept in the block TON: the radio registers 0x94 to 0x97 of each chain, five of the block RADIO_REGS (0 when the reads are
 * off), and the second set (os_tone_save); then bit 7 of BR is cleared, bit 7 of BT set, and bits 12 and 28 of REG_RADIO_CTRL_3.
 * Every time, for each chain: its register 0x95 takes the two gains of r, from tables chosen by the band; 0x96 and 0x97 take q and the pair of b (4 and 6 for b = 0x1E in
 * the width 5, else from PAIR). Then a goes to the three registers 0x1D88 to 0x1D90, m to 0x6E0 to 0x6E8 of the block, bit 12 of REG_RADIO_CTRL_3 goes off and on, and bit
 * 7 of 0x6E8 on and off: the tone starts.
 * The writes are done only when they are allowed (IO_WRITE_ON). */
uint32_t os_tone_start(uint32_t p, uint32_t m)
{
	static const uint8_t t0[8] = { 2, 3, 4, 5, 5, 6, 7, 0 };       /* key 0: high field */
	static const uint8_t t1[8] = { 2, 3, 4, 5, 6, 7, 7, 0 };       /* key other */
	static const uint8_t u0[8] = { 2, 2, 2, 2, 3, 3, 3, 0 };       /* key 0: low field */
	static const uint8_t u1[8] = { 2, 2, 2, 2, 2, 2, 3, 0 };       /* key other */
	uint32_t s = p + DEV_TONE, rd, wr, i, v, a, b, q, r, hi, lo, x, y, w;

	if (R32(s + TON_ON) == 0) {
		if (R32(s + TON_SAVED) == 0) {
			for (i = 0; i < 16; i++) {
				static const uint8_t off[4] = { TON_REG_94, TON_REG_95, TON_REG_96, TON_REG_97 };

				R8(s + off[i >> 2] + (i & 3)) = os_reg_read(0x1194 + 0x100 * (i & 3) + (i >> 2));
			}
			rd = R32(IO_READ_ON);
			R8(s + TON_1D88) = blk_rd(rd, RADIO_REGS + 0x1D88) & 0x3F;
			R8(s + TON_1D8C) = blk_rd(rd, RADIO_REGS + 0x1D8C) & 0x3F;
			R8(s + TON_1D90) = blk_rd(rd, RADIO_REGS + 0x1D90) & 0x3F;
			R8(s + TON_6B8) = blk_rd(rd, RADIO_REGS + 0x6B8) & 7;
			R8(s + TON_6BC) = blk_rd(rd, RADIO_REGS + 0x6BC);
			os_tone_save(p);
			rd = R32(IO_READ_ON);
			v = blk_rd(rd, RADIO_REGS + 0x6B8) & 0xF8;
			if (R32(IO_WRITE_ON)) {
				R32(RADIO_REGS + 0x6B8) = v;
				R32(RADIO_REGS + 0x6BC) = 0;
			}
			R32(s + TON_SAVED) = 1;
		}
		rd = R32(IO_READ_ON);
		v = blk_rd(rd, BR) & ~0x80u;
		wr = R32(IO_WRITE_ON);
		if (wr)
			R32(BR) = v;
		v = blk_rd(rd, BT) | 0x80;
		if (wr)
			R32(BT) = v;
		if (wr) {
			R32(BU) = 0x80;
			R32(BV) = 0;
			R32(RADIO_REGS + 0x6CC) = 0x58;
		}
		R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) | 0x10001000;
		R32(s + TON_ON) = 1;
	}
	a = m & 0x3F;
	q = (m >> 12) & 3;
	b = (m >> 6) & 0x3F;
	r = (m >> 14) & 7;
	if (R32(IO_WRITE_ON))
		R32(BV) = 0;
	os_reg_write(0x1594, 0x1A);
	hi = R32(p + DEV_BAND) == 0 ? t0[r] : t1[r];
	lo = R32(p + DEV_BAND) == 0 ? u0[r] : u1[r];
	for (i = 0; i < 4; i++) {
		v = ((i << 8) + 0x100) | 0x1095;
		os_reg_write(v, (os_reg_read(v) & 0x83) | hi << 4 | lo << 2);
	}
	if (b == 0x1E && R32(p + DEV_WIDTH) == 5) {
		x = 4;
		y = 6;
	} else {
		x = R8(PAIR + 2 * b);
		y = R8(PAIR + 2 * b + 1);
	}
	for (i = 0; i < 4; i++) {
		w = (i << 8) + 0x100;
		v = w | 0x1096;
		os_reg_write(v, ((q << 4) + 0x10) | x | (os_reg_read(v) & 0x88));
		v = w | 0x1097;
		os_reg_write(v, (os_reg_read(v) & 0xF8) | y);
	}
	rd = R32(IO_READ_ON);
	wr = R32(IO_WRITE_ON);
	v = blk_rd(rd, RADIO_REGS + 0x1D88) & 0xC0;
	if (wr)
		R32(RADIO_REGS + 0x1D88) = v | a;
	v = blk_rd(rd, RADIO_REGS + 0x1D8C) & 0xC0;
	if (wr)
		R32(RADIO_REGS + 0x1D8C) = v | a;
	v = blk_rd(rd, RADIO_REGS + 0x1D90) & 0xC0;
	if (wr)
		R32(RADIO_REGS + 0x1D90) = v | a;
	w = r << 14 | q << 12 | b << 6 | a;
	if (wr) {
		R32(RADIO_REGS + 0x6E0) = w & 0xFF;
		R32(RADIO_REGS + 0x6E4) = (w >> 8) & 0xFF;
		R32(RADIO_REGS + 0x6E8) = w >> 16;
	}
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) & ~0x1000u;
	os_delay(1);
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) | 0x1000;
	os_delay(1);
	v = (blk_rd(R32(IO_READ_ON), RADIO_REGS + 0x6E8) & 0x7F) | 0x80;
	if (R32(IO_WRITE_ON))
		R32(RADIO_REGS + 0x6E8) = v;
	os_delay(1);
	if (R32(IO_WRITE_ON))
		R32(RADIO_REGS + 0x6E8) = v & 0x7F;
	os_delay(3);
	if (R32(IO_WRITE_ON))
		R32(BV) = 0x40;
	return 0x40;
}

/* ---- the rates of the answers */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x44460, 10 B: ten rate numbers, for AIR_ACK_US_2 */
const uint8_t bytes_44460[10] NAMED(0x44460) = {
	0x05, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0C, 0x0C, 0x0C
};
/* 0x3A8C, 12 B: name given by os_answer_rates_set */
const char s_rateindex_3a8c[12] NAMED(0x3A8C) = "rateindex";


uint32_t os_frame_time(uint32_t a, uint32_t b);
uint32_t os_mac_rates_set(void);
uint32_t os_ring_push2(uint32_t a);
uint32_t os_ring_push1(uint32_t a);

/* the shift of the ARM by a register: 32 or more gives 0 */
static inline uint32_t lsr_reg(uint32_t v, uint32_t s)
{
	s &= 0xFF;
	return s >= 32 ? 0 : v >> s;
}

/* stock 0x3A98: the rates of the answers and their times, from the settings. Registers 0x8000A100 + 4 n, one for each legacy rate n: bits 16..19 = number of
 * the rate the answer comes at (the
 * fastest basic one not above n, else a mandatory one of the standard), bit 20 = short preamble, bits 21.. = the antennas.
 * - the four times of the 802.11b preambles change by 96 us with the length of the preamble
 * - LEGACY_BASIC takes its bits 7 from CFG_RATES, then the registers follow, from the slowest rate up
 * - the first basic rate gives CFG_ANSWER_WORD
 * - the times of the answers: AIR_ANSWER_RATE, AIR_ACK_US, and three lists that nobody reads
 * Returns the last time stored, as the stock leaves it. */
uint32_t os_answer_rates_set(void)
{
	uint32_t i, j, m, v, w, n, x, rate, basic, to, reg, len, sifs, band, more, first_b = 0xFFFFFFFFu, first = 0xFFFFFFFFu, last_b = 0xFFFFFFFFu, last = 0xFFFFFFFFu;
	uint32_t antennas, has_b = 0, has = 0;

	if (R8(CFG_LONG_PREAMBLE) != R8(CFG_LONG_PREAMBLE_WANTED)) {
		for (i = 0; i < 4; i++) {
			reg = MAC_REGS + 4 * i;
			v = (uint16_t)R32(reg + 0x1C4);
			v = R8(CFG_LONG_PREAMBLE) ? v - 96 : v + 96;
			R32(reg + 0x1C4) = v | (v << 16);
			reg += 0x6B4;
			w = R32(reg);
			w = R8(CFG_LONG_PREAMBLE) ? w - 96 : w + 96;
			R32(reg) = w;
		}
		R8(CFG_LONG_PREAMBLE) = R8(CFG_LONG_PREAMBLE_WANTED);
	}
	antennas = R32(TX_ANTENNAS);
	for (i = 0; i < 6; i++) {
		x = R8(LEGACY_BASIC + 2 * i);
		w = R8(LEGACY_BASIC + 2 * i + 1);
		R8(LEGACY_BASIC + 2 * i) = x & ~0x80u;
		R8(LEGACY_BASIC + 2 * i + 1) = w & ~0x80u;
	}
	for (m = 0; m < 12; m++) {
		rate = R8(CFG_RATES + m);
		n = rate & ~0x80u;
		for (j = 0; j < 12; j++) {
			if (R8(LEGACY_BASIC + j) == n)
				R8(LEGACY_BASIC + j) = rate;
		}
	}
	for (i = 0; i < 12; i++) {
		basic = R8(LEGACY_BASIC + i);
		n = R8(LEGACY_NUMBERS + ((basic & ~0x80u) >> 1));
		if (basic == 0)
			break;
		reg = MAC_REGS + 4 * n;
		v = R8(reg + 0x100);
		if (n < 5) {
			band = R16(CFG_BAND);
			if (band == 2) {
				if (basic & 0x80) {
					last_b = n;
					if ((int32_t)first_b < 0)
						first_b = last_b;
					has_b = 1;
				} else if (has_b == 0) {
					if (n == 0 || n == 1)
						last_b = n;
				}
			}
			v |= last_b << 16;
			if (n != 0 && R8(CFG_LONG_PREAMBLE) == 0)
				v |= 0x100000;
			w = R8(CFG_TX_ANTENNAS) << 21;
			w |= w << 3;
			w = (w & 0xC600000) | v;
		} else {
			if (basic & 0x80) {
				has = 1;
				last = n;
				if ((int32_t)first < 0) {
					first = last;
					if (R16(CFG_BAND) == 1)
						antennas = lsr_reg(R32(CFG_OFDM_ANTENNAS), n * 4 - 0x14) & 0xF;
				}
			} else if (has == 0) {
				if (n == 5 || n == 7 || n == 9)
					last = n;
			}
			to = R32(TX_ANTENNAS);
			band = R16(CFG_BAND);
			v |= last << 16;
			if (band == 1)
				to = lsr_reg(R32(CFG_OFDM_ANTENNAS), n * 4 - 0x14) & 0xF;
			w = to << 21;
			w |= w << 3;
			w = (w & 0xC600000) | v;
		}
		R32(reg + 0x100) = w;
	}
	v = R32(REG_RATE(12));
	w = R8(REG_RATE(13));
	x = R8(REG_RATE(4));
	n = R32(REG_RATE(3));
	R32(REG_RATE(13)) = (v & ~0xFFu) | w;
	R32(REG_RATE(4)) = (n & ~0xFFu) | x;
	if ((int32_t)first_b < 0) {
		R8(CFG_OFDM_FIRST) = first;
		first_b = first;
		to = R32(TX_ANTENNAS);
		if (R16(CFG_BAND) == 1)
			to = antennas;
	} else {
		to = R32(CFG_TX_ANTENNAS);
		R8(CFG_OFDM_FIRST) = 0;
	}
	w = first_b << 8;
	v = w | (to << 24);
	x = R8(CFG_POWER_NUMBERS + first_b);
	x = v | (x << 16);
	R32(CFG_ANSWER_WORD) = x;
	R32(CFG_ANSWER_WORD_2) = x;
	x = os_frame_time(24, w);
	R16(CFG_ANSWER_US) = x;
	R16(CFG_ANSWER_US_2) = x;
	os_mac_rates_set();
	os_cau_tab();
	os_cau_load();
	os_cau_fill();
	more = R8(CFG_SIGNAL_US);
	for (j = 0; j < 13; j++) {
		sifs = R16(AIR_SIFS);
		x = (R32(REG_RATE(j)) >> 16) & 0xF;
		if (x >= 13)
			continue;
		R8(AIR_ANSWER_RATE + j) = x;
		if (R8(LEGACY_RATES + j) == 0)
			continue;
		rate = R8(LEGACY_RATES + x);
		if (x <= 3) {
			x = ROM_UDIV(rate + 0xDF, rate) + 0xC0;
		} else {
			rate <<= 1;
			x = 0x14 + 4 * ROM_UDIV(rate + 0x85, rate) + more;
		}
		R16(AIR_ACK_US + 2 * j) = x + sifs;
	}
	for (i = 0; i < 10; i++) {
		x = R8(RATE_KEYS + i);
		n = R8(AIR_ANSWER_RATE + x);
		R16(AIR_ACK_US_2 + 2 * i) = R16(AIR_ACK_US + 2 * x);
		if (n >= 13) {
			os_ring_push2(0xDEADDEAD);
			os_ring_push1(0x3A8C);
			os_ring_push1(n);
			len = 0;
		} else {
			rate = R8(LEGACY_RATES + n);
			if (n <= 3) {
				len = ROM_UDIV(rate + 0x1BF, rate) + 0xC0;
			} else {
				rate <<= 1;
				len = 0x14 + 4 * ROM_UDIV(rate + 0xF5, rate) + R8(CFG_SIGNAL_US);
			}
		}
		len += R16(AIR_SIFS);
		R16(AIR_28_US + 2 * i) = len;
		R16(AIR_28_US_MORE + 2 * i) = len + 0x28;
	}
	return len;
}
