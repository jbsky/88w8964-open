/* power.c - power of the chains and of the radio blocks */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the baseband bank programming 0x1747C */

#define HT(p) R16(COL_INDEX + 2 * R32((p) + 0xEC))
#define BW os_bank_write

/* stock 0x1747C (p, f, x): f = 0 only clears bit 7 of bank register 0x3B7 and zeroes 0x3B5 / 0x3CC.  Else q = os_rec_find_freq(word p+0xE8, byte
 * p+0xE0, 0) (0xFF gives 1), os_pwr_tab(p, 2, x, q, 0), the answer of register 0x21B7 selects r = 2 (bits 0..1 clear), 1 (1) or 0; bank 0x4F = 0xA1,
 * 0x803 bit 2 cleared; the byte tables CAL_PAIRS_A / CAL_PAIRS_A_2 [48 q + 12 h + 4 r + k] (h = halfword COL_INDEX[word p+0xEC]) feed the bank registers 0x3C4 /
 * 0x3C5 (k 0), 0x3F1 / 0x3F2 (1), 0x3F3 / 0x3F4 (2), 0x48C / 0x48D (3); for j = 0..3 the words CAL_LEVELS_1 + 192 q + 48 h + 16 x + 4 j (and 0x540 further)
 * | 0x80 go to registers 0x209B / 0x209C | (0x100 + 0x100 j); 0x803 bit 0 is cleared; the tables CAL_PAIRS_B / CAL_PAIRS_B_2 [48 q + ...] feed 0x3BE / 0x3BF, 0x3DF /
 * 0x3E0, 0x3E1 / 0x3E2, 0x3E3 / 0x3E4; the last fixed writes (0x3B7 bit 7 off, 0x80, 0x7F, 0x3B5, 0x3CC, 0x3B8, 0x3B9, 0x3B6, 0x10B bit 7 on).  Returns 0. */
uint32_t os_pwr_prog(uint32_t p, uint32_t f, uint32_t x)
{
	uint32_t q, r, v, t, u, j, s, k;

	if (f == 0) {
		BW(0x3B7, os_bank_read(0x3B7) & 0x7F);
		BW(0x3B5, 0);
		BW(0x3CC, 0);
		return 0;
	}
	q = os_rec_find_freq(R32(p + DEV_BAND), R8(p + DEV_CHANNEL), 0);
	if (q == 0xFF)
		q = 1;
	BW(0x4F, 0xA1);
	os_pwr_tab(p, 2, x, q, 0);
	v = os_reg_read(0x21B7);
	if ((v & 3) == 0)
		r = 2;
	else if ((v & 3) == 1)
		r = 1;
	else
		r = 0;
	BW(0x803, os_bank_read(0x803) & 0xFB);
	s = 3 * q;
	static const uint16_t rg[8] = {0x3C4, 0x3C5, 0x3F1, 0x3F2, 0x3F3, 0x3F4, 0x48C, 0x48D};
	for (k = 0; k < 8; k++) {
		t = (k & 1) ? CAL_PAIRS_A_2 : CAL_PAIRS_A;
		BW(rg[k], R8(t + 16 * s + 12 * HT(p) + 4 * r + (k >> 1)));
	}
	for (j = 0; j < 4; j++) {
		u = 0x100 + (j << 8);
		v = CAL_LEVELS_1 + 64 * s + 48 * HT(p) + 16 * x + 4 * j;
		os_reg_write(0x209B | u, R32(v) | 0x80);
		v = CAL_LEVELS_1 + 0x540 + 64 * s + 48 * HT(p) + 16 * x + 4 * j;
		os_reg_write(0x209C | u, R32(v) | 0x80);
	}
	BW(0x803, os_bank_read(0x803) & 0xFE);
	{
		static const uint16_t rh[8] = {0x3BE, 0x3BF, 0x3DF, 0x3E0, 0x3E1, 0x3E2, 0x3E3, 0x3E4};
		for (k = 0; k < 8; k++) {
			t = (k & 1) ? CAL_PAIRS_B_2 : CAL_PAIRS_B;
			BW(rh[k], R8(t + 16 * s + 12 * HT(p) + 4 * r + (k >> 1)));
		}
	}
	BW(0x3B7, os_bank_read(0x3B7) & 0x7F);
	BW(0x80, 0xC1);
	BW(0x7F, 0xFF);
	BW(0x3B5, 1);
	BW(0x3CC, 7);
	BW(0x3B8, 0x18);
	BW(0x3B9, (os_bank_read(0x3B9) & 0xF8) | 2);
	BW(0x3B6, (os_bank_read(0x3B6) & 0xF0) | 0x8F);
	BW(0x10B, os_bank_read(0x10B) | 0x80);
	return 0;
}

/* ------------------------------------------------------------------ 0x406AC */
/* maps of RATE_MAPS, 48 bytes for a group of two, 48 for three: four words for each number of streams, 20 to 160 MHz */
#define MAP_GROUP	0x78	/* the VHT MCS of a MU group, long guard interval */
#define MAP_GROUP_SHORT	0xD8	/* with the short one */

/* stock 0x406AC: the rates that a station may be sent at in a MU group (p = its second record, RCT), b = the chains in use, 1 to 3 (else nothing and 0), c =
 * 1 for a group of three. For its highest number of streams, and at its width only, the VHT MCS that it receives,
 * that the interface announces and that the maps allow go to RCT_RATES (os_rate_enter_new), with the short guard interval too when it can; MCS 6 with three
 * streams at 80 MHz and 9 at 160 do not exist. RCT_MU_INDEX = the index of MCS RATE_MU_MCS, under which the station is too slow for
 * its group; in its first record, the index of the fastest rate it uses alone that is not faster than that one. Returns 1. */
uint32_t os_mu_rates_plan(uint32_t p, uint32_t b, uint32_t c)
{
	uint16_t A[4], B[4];
	uint32_t n = R32(p + RCT_STATION), w, h, lvl, bit, rec, r4 = 0, r6, r0, y = 0, k, fp, base8, ap, i, f, t, r7, d8, e;
	int32_t s;

	w = R32(MCS_MAPS + 0x10);
	A[0] = w;
	A[1] = w >> 16;
	w = R32(MCS_MAPS + 0x14);
	A[2] = w;
	A[3] = w >> 16;
	w = R32(MCS_MAPS + 0x1C);
	B[2] = w;
	B[3] = w >> 16;
	w = R32(MCS_MAPS + 0x18);
	B[0] = w;
	B[1] = w >> 16;
	h = os_rate_map_column();
	lvl = os_sta_width((uint16_t)n);
	bit = os_sta_short_gi((uint16_t)n, lvl) & 0xFF;
	w = R32(p + RCT_STATION);
	r6 = R8(STA(w) + ASSOC_BSS);
	base8 = R32(BCN_ELEMENTS) + BEL_SIZE * r6;
	if (h > 1 || b > 3 || b == 0)
		return 0;
	os_memset_std((uint8_t *)(uintptr_t)(p + RCT_RATES), 0, 58 * RCE_SIZE);
	rec = STA(n);
	R32(p + RCT_LAST) = 0xFF;
	w = R32(rec + ASSOC_PEER + PEER_VHT_CAPS);
	r0 = 0xFFFF;
	if (w != 0) {
		r0 = R8(rec + ASSOC_PEER + PEER_VHT_RATES) | (R32(rec + ASSOC_PEER + PEER_VHT_RATES_1) << 8);
		if ((0x30 & ~r0) != 0)
			r4 = 2;
		else if ((0xC & ~r0) != 0)
			r4 = 1;
		if (b == 2) {
			if (r4 == 2)
				r4 = 1;
		} else if (b == 1) {
			if (r4 > 1)
				r4 = 0;
		}
	}
	for (i = 0; i < 3; i++) {
		f = r0 & 3;
		A[i] = f == 0 ? 0xFF : f == 1 ? 0x1FF : f == 2 ? 0x3FF : 0;
		r0 >>= 2;
	}
	if (r6 < 0x10 && R32(BCN_MODE) >= 0x10) {
		r0 = R8(base8 + BEL_VHT_RATES) | (R8(base8 + BEL_VHT_RATES_1) << 8) | (R8(base8 + BEL_VHT_RATES_2) << 16) | (R8(base8 + BEL_VHT_RATES_3) << 24);
		for (i = 0; i < 3; i++) {
			f = r0 & 3;
			B[i] = f == 0 ? 0xFF : f == 1 ? 0x1FF : f == 2 ? 0x3FF : 0;
			r0 >>= 2;
		}
	}
	if (w == 0)
		return 1;
	rec = RATE_MAPS + 48 * c + 16 * r4;
	for (k = 0; k < 10; k++) {
		y = lvl == 5 ? 3 : lvl == 4 ? 2 : lvl;
		fp = 1u << k;
		ap = rec + 4 * y;
		if (((B[r4] & fp) & (R32(ap + MAP_GROUP) & A[r4])) != 0 &&
		    !((y == 2 && r4 == 2 && k == 6) || (y == 3 && r4 == 2 && k == 9))) {
			t = os_rate_enter_new(p, 2, (k | (r4 << 4)) & 0xFF, y, 0) & 0xFF;
			if (t == 0xFF)
				goto fin;
			if (k == R32(RATE_MU_MCS))
				R32(p + RCT_MU_INDEX) = t;
		}
		if (bit != 0 && ((R32(ap + MAP_GROUP_SHORT) & A[r4]) & (B[r4] & fp)) != 0 &&
		    !((y == 2 && r4 == 2 && k == 6) || (y == 3 && r4 == 2 && k == 9))) {
			t = os_rate_enter_new(p, 2, (k | (r4 << 4)) & 0xFF, y, 1) & 0xFF;
			if (t == 0xFF)
				goto fin;
			R32(RCT_RATE(p, t) + RCE_WORD) |= 0x40;
		}
	}
fin:
	w = R32(RCT_RATE(p, R32(p + RCT_MU_INDEX)) + RCE_WORD);
	e = w;
	d8 = os_rate_speed(&e);
	r7 = RCT_OF(R32(p + RCT_STATION));
	s = (int32_t)R32(r7 + RCT_LAST);
	while (s >= 0) {
		w = R32(RCT_RATE(r7, s) + RCE_WORD);
		if ((w & 3) == 2 && ((w >> 4) & 3) == y && r4 == (((w >> 8) & 0x7F) >> 4)) {
			e = w;
			if (os_rate_speed(&e) <= d8) {
				R32(r7 + RCT_MU_INDEX) = s;
				break;
			}
		}
		s--;
	}
	return 1;
}

/* ---- 0xA09C (switches the power / clock state of a unit's radio block on or off: a few RAM control words, then the MMIO bit fields, then
 * os_tone_pins) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x44B30, 56 B: RATE_TAB: words indexed by the level, written to 0x8000A888 */
const uint32_t rate_tab_44b30[14] NAMED(0x44B30) = {
	0x0000000A, 0x00000014, 0x00000037, 0x0000006E, 0x000000DC, 0x0000000B, 0x0000000F, 0x0000000A,
	0x0000000E, 0x00000009, 0x0000000D, 0x00000008, 0x0000000C, 0x00000007
};

uint32_t os_cmd_is_28(uint32_t p);
void os_tone_pins(const uint8_t *p, uint32_t on);

#define CTL_A88C        (MAC_REGS + 0x88C)              /* low two bits set while on */
#define CLK_AC24        (MAC_REGS + 0xC24)              /* source id (0x86) and its parameter word (+4) */
#define RATE_TAB        0x44B30                 /* word table indexed by the level */

#define M_B0    (RADIO_REGS + 0xB0)
#define M_4030  (RADIO_REGS + 0x30)
#define M_A8    (RADIO_REGS + 0xA8)
#define M_BC    (RADIO_REGS + 0xBC)
#define M_FC    (RADIO_REGS + 0xFC)
#define M_4504  (RADIO_REGS + 0x504)
#define M_44FC  (RADIO_REGS + 0x4FC)

/* byte field of an MMIO word: the low byte (only read when rd is set, else 0) with the bits clr cleared and set set is
 * written back as a whole word when wr is set */
static inline void field(uint32_t addr, uint32_t rd, uint32_t wr, uint32_t clr, uint32_t set)
{
	uint32_t v = rd ? R32(addr) & 0xFF : 0;

	v = (v & ~clr) | set;
	if (wr)
		R32(addr) = v;
}

/* stock 0xA09C: p the unit, on the new state, mode (1 or 2: other source, level forced to 5) and n (the level, below 5
 * lowers the bit 0x80) select the RAM words while on, arg goes to 0x8000A880.  The word +0xF0 of the unit (0, 1, other)
 * chooses the bit 0x40 of 0xA0004030 / 0xA00040FC.  Returns 1. */
uint32_t os_tone_set(uint32_t p, uint32_t on, uint32_t mode, uint32_t n, uint32_t arg)
{
	uint32_t v, rd, wr, k;

	if (on) {
		uint32_t sb = R32(REG_RADIO_CTRL_2) & ~0x380;
		uint32_t fb = 0xFFFF80 | (n & 0x3F);

		if (mode == 1) {
			sb |= 0x100;
			n = 5;
			R32(CLK_AC24) = 0x86;
			R32(CLK_AC24 + 4) = fb;
		} else if (mode == 2) {
			sb |= 0x200;
			n = 5;
			R32(CLK_AC24) = 0x86;
			R32(CLK_AC24 + 4) = fb;
		} else
		if (n < 5) {
			sb |= 0x80;
		}
		R32(REG_RADIO_CTRL_2) = sb;
		R32(REG_RADIO_CTRL) |= 0x2000;
		R32(MAC_REGS + 0x888) = R32(RATE_TAB + 4 * n);
		v = R32(p + 0x50);
		R32(REG_RADIO_CTRL_3) |= 0xF10001 | v << 4;
		R32(CTL_A88C) |= 3;
	} else {
		R32(REG_RADIO_CTRL_2) &= ~0x380;
		R32(REG_RADIO_CTRL) &= ~0x2000;
		R32(CLK_AC24) = 0;
		R32(CLK_AC24 + 4) = 0;
		R32(CTL_A88C) &= ~3;
		R32(REG_RADIO_CTRL_3) &= 0xFF0FFF0F;
	}
	v = R32(REG_RADIO_CTRL);
	if (on) {
		R32(REG_RADIO_CTRL) = v | 0x20;
		if (os_cmd_is_28(p))
			R32(MAC_REGS + 0xEE0) &= ~0x200;
		R32(MAC_REGS + 0x650) = 0;
		R32(MAC_REGS + 0x880) = arg;
		R32(MAC_REGS + 0x884) = 0x400;
		rd = R32(IO_READ_ON);
		wr = R32(IO_WRITE_ON);
		field(M_B0, rd, wr, 0, 0x20);
		field(M_4504, rd, wr, 0, 8);
		k = R32(p + DEV_SECOND_ABOVE);
		if (k == 0)
			field(M_4030, rd, wr, 0x40, 0);
		else if (k == 1)
			field(M_4030, rd, wr, 0, 0x40);
		if (k == 0 || k == 1)
			field(M_FC, rd, wr, 0x40, 0);
		else
			field(M_FC, rd, wr, 0, 0x40);
		field(M_A8, rd, wr, 0xC, 4);
		if (wr)
			R32(M_44FC) = 0;
		field(M_BC, rd, wr, 0x40, 0);
		os_tone_pins((const uint8_t *)p, on);
		R32(CTL_A88C) = 3;
	} else {
		R32(REG_RADIO_CTRL) = v & ~0x20;
		os_tone_pins((const uint8_t *)p, 0);
		R32(CTL_A88C) = 0;
		rd = R32(IO_READ_ON);
		wr = R32(IO_WRITE_ON);
		field(M_B0, rd, wr, 0x20, 0);
		field(M_4504, rd, wr, 8, 0);
		field(M_FC, rd, wr, 0x40, 0);
		field(M_4504, rd, wr, 8, 0);
		field(M_A8, rd, wr, 0xC, 0);
		if (wr)
			R32(M_44FC) = 0;
		field(M_BC, rd, wr, 0, 0x40);
		if (os_cmd_is_28(p))
			R32(MAC_REGS + 0xEE0) |= 0x200;
	}
	return 1;
}
