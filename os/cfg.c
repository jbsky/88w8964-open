/* cfg.c - configuration of the radio: requests, timers, parameters given by the host */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "open_calls.h"
#include "../named/named.h"

/* ------------------------------------------------------------------ 0x11224 */
/* stock 0x11224: put a 0x13-byte record.  The index i (r0) must be below 7, else 0.  The bit i of the byte CAL_RANGES + 0x214 + n is set, then
 * the 0x13 bytes at the source s are copied by the stock service 0x44148 to CAL_RANGES + 76 * i + 19 * n.  Returns 1. */
uint32_t os_rec_put(uint32_t i, uint32_t s, uint32_t n)
{
	if (i >= 7)
		return 0;
	R8(CAL_RANGES + n + 0x214) = (uint8_t)(R8(CAL_RANGES + n + 0x214) | (1u << i));
	os_memmove_lib((uint8_t *)(uintptr_t)(CAL_RANGES + 76 * i + 19 * n), (const uint8_t *)(uintptr_t)(s), 0x13);
	return 1;
}

/* ------------------------------------------------------------------ 0x11274 */
/* stock 0x11274: get a record: when the index i (r0) is below 7 and the bit i of the byte CAL_RANGES + 0x214 + n (r2) is set, the 0x13 bytes at
 * CAL_RANGES + 76 * i + 19 * n are copied to d (r1) by the stock service 0x44148 and 1 is returned; else 0. */
uint32_t os_rec_get(uint32_t i, uint32_t d, uint32_t n)
{
	if (i >= 7)
		return 0;
	if ((R8(CAL_RANGES + n + 0x214) & (1u << i)) == 0)
		return 0;
	os_memmove_lib((uint8_t *)(uintptr_t)(d), (const uint8_t *)(uintptr_t)(CAL_RANGES + 76 * i + 19 * n), 0x13);
	return 1;
}

/* ------------------------------------------------------------------ 0x21034 */
/* stock 0x21034: an interrupt of the MAC (bit 1 of REG_IRQ_CAUSE_A): the visit of another channel ends and the transmitter starts again. Returns 0. */
uint32_t os_tx_restart_irq_a(void)
{
	R32(TX_RESETS_A) = R32(TX_RESETS_A) + 1;
	R32(REG_TX_CTRL) = 0x14000;
	R32(TX_RESET_ON) = 1;
	os_visit_give_up();
	os_tx_reset();
	R32(TX_RESET_ON) = 0;
	return 0;
}

/* ------------------------------------------------------------------ 0x35AD0 */
/* stock 0x35AD0 (request record p): the stock service 0x28BB8(0, p + 0xB, byte +0xA, byte +9, byte +8).  Returns its result. */
uint32_t os_mu_group_cmd(const uint8_t *p)
{
	return os_mu_group_set(0, (const uint16_t *)(uintptr_t)((uintptr_t)p + 0xB), p[0xA], p[9], p[8]);
}

/* ------------------------------------------------------------------ 0x2050 */
/* stock 0x2050: the HT capabilities element of the command p; the stock then gave them to a function that does nothing in this firmware. Returns
 * CFG_CHANNEL_WANTED. */
uint32_t os_cmd_ht_caps(const uint8_t *p)
{
	os_memcpy((uint8_t *)CFG_HT_CAPS, p + 5, 0x1C);
	R8(CFG_START_4A) = p[4];
	return R16(CFG_CHANNEL_WANTED);
}

/* ------------------------------------------------------------------ 0x12CFC */
/* stock 0x12CFC (a, b, d, n): the index k = the stock service 0x440F8(a, b & 0xFF, n); when k is below 7 and the bit k of the byte
 * CAL_49 + n + 0x70 is set, the four bytes at CAL_49 + 16 * k + 4 * n are copied to d (returns 1), else d gets four zero bytes (returns 0). */
uint32_t os_tab4_get(uint32_t a, uint32_t b, uint8_t *d, uint32_t n)
{
	uint32_t k = os_rec_find_freq(a, b & 0xFF, n);
	uint32_t r;

	if (k < 7 && (R8(CAL_49 + n + 0x70) & (1u << k)) != 0) {
		r = CAL_49 + 16 * k + 4 * n;
		R8((uintptr_t)d + 0) = R8(r);
		R8((uintptr_t)d + 1) = R8(r + 1);
		R8((uintptr_t)d + 2) = R8(r + 2);
		R8((uintptr_t)d + 3) = R8(r + 3);
		return 1;
	}
	R8((uintptr_t)d + 0) = 0;
	R8((uintptr_t)d + 1) = 0;
	R8((uintptr_t)d + 2) = 0;
	R8((uintptr_t)d + 3) = 0;
	return 0;
}

/* the two 16-bit table readers 0x12A5C / 0x12B14: the index k = 0x440F8((a >> 16) | (b << 16), (b >> 16) & 0xFF, n), the row m = 0x44190(b >> 24);
 * when k is below 7 and the bit k of the byte base + n + 0x540 is set, the first two bytes of the word at base + 192 * k + 48 * n + 12 * m + 4 * e go to d
 * (returns 1), else 0 */
static inline __attribute__((always_inline)) uint32_t tab2_get(uint32_t base, uint32_t a, uint32_t b, uint8_t *d, uint32_t n, uint32_t e)
{
	uint32_t k = os_rec_find_freq((a >> 16) | (b << 16), (b >> 16) & 0xFF, n);
	uint32_t m = ((g1_t)os_code_map_width)(b >> 24);
	uint32_t r, v;

	if (k < 7 && (R8(base + n + 0x540) & (1u << k)) != 0) {
		r = base + 192 * k + 48 * n + 12 * m + 4 * e;
		v = R8(r) | (R8(r + 1) << 8) | (R8(r + 2) << 16) | ((uint32_t)R8(r + 3) << 24);
		R8((uintptr_t)d + 0) = (uint8_t)v;
		R8((uintptr_t)d + 1) = (uint8_t)(v >> 8);
		return 1;
	}
	return 0;
}

/* ------------------------------------------------------------------ 0x12A5C */
/* stock 0x12A5C (a, b, d, n, e): tab2_get on the table CAL_47 */
uint32_t os_tab2_get_a(uint32_t a, uint32_t b, uint8_t *d, uint32_t n, uint32_t e)
{
	return tab2_get(CAL_47, a, b, d, n, e);
}

/* ------------------------------------------------------------------ 0x12B14 */
/* stock 0x12B14 (a, b, d, n, e): tab2_get on the table CAL_48 */
uint32_t os_tab2_get_b(uint32_t a, uint32_t b, uint8_t *d, uint32_t n, uint32_t e)
{
	return tab2_get(CAL_48, a, b, d, n, e);
}

/* ------------------------------------------------------------------ 0x12BCC */
/* stock 0x12BCC (a, b, d, f, n, e): k = 0x440F8((a >> 16) | (b << 16), (b >> 16) & 0xFF, n); when k is below 7 and the bit k of the byte
 * CAL_45 + n + 0x2A0 is set, the first two bytes of the record at CAL_45 + 96 * k + 24 * n + 8 * e go to d and the last two to f (returns 1),
 * else 0. */
uint32_t os_tab2_get_pair(uint32_t a, uint32_t b, uint8_t *d, uint8_t *f, uint32_t n, uint32_t e)
{
	uint32_t k = os_rec_find_freq((a >> 16) | (b << 16), (b >> 16) & 0xFF, n);
	uint32_t r, w1, w0;

	if (k < 7 && (R8(CAL_45 + n + 0x2A0) & (1u << k)) != 0) {
		r = CAL_45 + 96 * k + 24 * n + 8 * e;
		w0 = R8(r + 4) | (R8(r + 5) << 8) | (R8(r + 6) << 16) | ((uint32_t)R8(r + 7) << 24);
		w1 = R8(r) | (R8(r + 1) << 8) | (R8(r + 2) << 16) | ((uint32_t)R8(r + 3) << 24);
		R8((uintptr_t)d + 1) = (uint8_t)(w1 >> 8);
		R8((uintptr_t)d + 0) = (uint8_t)w1;
		R8((uintptr_t)f + 1) = (uint8_t)(w0 >> 8);
		R8((uintptr_t)f + 0) = (uint8_t)w0;
		return 1;
	}
	return 0;
}

/* ------------------------------------------------------------------ 0x20094 */
/* stock 0x20094 (a, b, c): the mode m = 2 (a = 0x30), 3 (a = 0x40), else 1 goes to the word RADAR_REGION, b to +0x28 and c to +0x5C; the
 * buffer (0xA00 bytes, aligned 0x20, from the stock service 0x23A8) is allocated once (byte RADAR_STATE).  Bank register 0x83 = 0x1B, a delay of
 * 0x3E8 units, then the ring registers REG_RADAR_CTRL (0), REG_RADAR_PULSES (the buffer), REG_RADAR_PULSES_MAX (0xA), REG_RADAR_READ (0), 0x8000AF98 (5) and, by mode, the
 * byte +3 (0x40 / 0x30) and REG_RADAR_CTRL (0x1001 / 0x1C01); bits 3-4 of REG_IRQ_MASK_B are set and bit 7 of the bank register 0x83 too.  Returns 0x83
 * (what the bank write leaves in r0). */
__attribute__((noipa)) uint32_t os_radar_setup(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t m = a == 0x30 ? 2 : (a == 0x40 ? 3 : 1);

	R32(RADAR_REGION) = m;
	R32(RADAR_PERIOD) = b;
	R32(RADAR_CALLBACK) = c;
	if (R8(RADAR_STATE) == 0) {
		R32(RADAR_PULSES) = os_alloc_pool1(0xA00, 0x20);
		R8(RADAR_STATE) = 1;
	}
	os_bank_write(0x83, 0x1B);
	os_delay(0x3E8);
	R32(REG_RADAR_CTRL) = 0;
	R32(REG_RADAR_PULSES) = R32(RADAR_PULSES);
	R32(REG_RADAR_PULSES_MAX) = 0xA;
	R32(REG_RADAR_READ) = 0;
	R32(MAC_REGS + 0xF98) = 5;
	if (R32(RADAR_REGION) == 2) {
		R8(RADAR_UNIT) = 0x40;
		R32(REG_RADAR_CTRL) = 0x1001;
	} else {
		R8(RADAR_UNIT) = 0x30;
		R32(REG_RADAR_CTRL) = 0x1C01;
	}
	R32(REG_IRQ_MASK_B) = R32(REG_IRQ_MASK_B) | 0x18;
	os_bank_write(0x83, os_bank_read(0x83) | 0x80);
	return 0x83;
}

/* ------------------------------------------------------------------ 0x561C */
/* stock 0x561C: the channel a, of the width b, is the one to use, with the flags c (CFG_FLAGS); bit 7: it is the one of the interfaces, kept to come back to.
 * The band follows: 5 GHz above 14
 * or with the width 3. From 15 to 27 the width comes from the number, unless the region is 0x23. Returns what the stock left in r0. */
uint32_t os_channel_note(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t t;

	if (a - 1 > 0xD || R8(CFG_WIDTH) == 3) {
		if (R16(BOARD_REGION) != 0x23 && a <= 0x1B) {
			if (a <= 0xA)
				b = 4;
			else if (a <= 0x13)
				b = 3;
			else
				b = 0;
		}
	}
	R16(CFG_CHANNEL) = (uint16_t)a;
	R8(CFG_WIDTH) = (uint8_t)b;
	R16(CFG_FLAGS) = (uint16_t)c;
	R16(CFG_NODE_CHANNEL) = 0;
	R16(CFG_NODE_FLAGS) = 0;
	R8(CFG_NODE_WIDTH) = 0;
	if ((c & 0x80) != 0) {
		R16(CFG_CHANNEL_WANTED) = (uint16_t)a;
		R8(CFG_WIDTH_WANTED) = (uint8_t)b;
		R16(CFG_FLAGS_WANTED) = (uint16_t)c;
	}
	t = (uint32_t)R16(CFG_CHANNEL) - 1 > 0xD ? 1 : (R8(CFG_WIDTH) != 3 ? 2 : 1);
	R16(CFG_BAND) = (uint16_t)t;
	R32(RADIO_AGAIN) = 1;
	return RETUNE_STATE;
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x469C8, 8 B: bank registers of the first byte set, by column c (os_bank_write) */
const uint16_t bank_regs_a_469c8[4] NAMED(0x469C8) = {
	0x0806, 0x0812, 0x081E, 0x082A
};

/* 0x469D0, 8 B: bank registers of the second byte set, by column c */
const uint16_t bank_regs_b_469d0[4] NAMED(0x469D0) = {
	0x0809, 0x0815, 0x0821, 0x082D
};

/* 0x469D8, 8 B: bank registers of the first set, 8-byte rows */
const uint16_t bank_regs_c_469d8[4] NAMED(0x469D8) = {
	0x0682, 0x0692, 0x06B1, 0x06C1
};

/* 0x469E0, 8 B: bank registers of the second set, 8-byte rows */
const uint16_t bank_regs_d_469e0[4] NAMED(0x469E0) = {
	0x068A, 0x069A, 0x06B9, 0x06C9
};
/* 0xD48023C4, 8 B: name given by os_node_chk */
const char s_stuck_d48023c4[8] NAMED(0xD48023C4) = "stuck";

/* ------------------------------------------------------------------ 0x35EF0 */
/* stock 0x35EF0 (host command 0x1179): the same with, when the byte + 8 is not 0, the channel, the width, the antennas and our address. Returns
 * CFG_CHANNEL_WANTED. */
uint32_t os_cmd_channel_info(const uint8_t *p)
{
	if (p[8] != 0) {
		R16(CFG_CHANNEL) = (uint16_t)(p[9] | (p[0xA] << 8));
		R8(CFG_WIDTH) = p[0xB];
		R32(RX_ANTENNAS) = p[0xC];
		R32(TX_ANTENNAS) = p[0xD];
		os_memcpy((uint8_t *)(CFG_ADDR), p + 0x2A, 6);
	}
	R8(CFG_START_4A) = p[0x30];
	os_memcpy((uint8_t *)CFG_HT_CAPS, p + 0xE, 0x1C);
	return R16(CFG_CHANNEL_WANTED);
}

/* ------------------------------------------------------------------ 0x2019C */
/* stock 0x2019C (a, unused, c): os_radar_setup(a, 0x13880, 0) (a tail call; the third argument is dropped). */
uint32_t os_radar_start(uint32_t a, uint32_t unused, uint32_t c)
{
	(void)unused;
	(void)c;
	return os_radar_setup(a, 0x13880, 0);
}

/* ------------------------------------------------------------------ 0x16AE0 */
/* stock 0x16AE0 (record p): when the word CAL_USABLE is set, k = the stock service 0x440F8(word +0xE8, byte +0xE0, 0) (0xFF read as 1); for
 * r = 0..2 and c = 0..3 the bank register table of BANKS_PAIRS_B + 2 * c (minus r) takes the byte CAL_PAIRS_B + 48 * k + 12 * h + 4 * r + c and the one of
 * BANKS_PAIRS_B_2 + 2 * c the byte CAL_PAIRS_B_2 + 48 * k + 12 * h + 4 * r + c, h = the halfword COL_INDEX + 2 * (word +0xEC)
 * (os_bank_write).  Returns 3 (0 when the word is clear). */
uint32_t os_bank_tab_rows(uint32_t p)
{
	uint32_t k, r, c, h, sb, s2;

	if (R32(PHY_CAL + 0x14) == 0)
		return 0;
	k = os_rec_find_freq(R32(p + DEV_BAND), R8(p + DEV_CHANNEL), 0);
	if (k == 0xFF)
		k = 1;
	sb = CAL_PAIRS_B + 48 * k;
	s2 = CAL_PAIRS_B + 0x150 + 48 * k;
	for (r = 0; r < 3; r++) {
		for (c = 0; c < 4; c++) {
			h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PAIRS_B + 2 * c) - r, R8(sb + 12 * h + 4 * r + c));
			h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PAIRS_B_2 + 2 * c) - r, R8(s2 + 12 * h + 4 * r + c));
		}
	}
	return 3;
}

/* ------------------------------------------------------------------ 0x1826C */
/* stock 0x1826C (record p): as 0x16AE0 with the tables CAL_PASSES + 32 * k (and + 0xE0), the row step 8 * h, two passes r = 0..1, the registers of
 * BANKS_PASSES + 2 * c / BANKS_PASSES_2 + 2 * c.  Returns 2 (0 when the word CAL_USABLE is clear). */
uint32_t os_bank_tab_passes(uint32_t p)
{
	uint32_t k, r, c, h, sb, s2;

	if (R32(PHY_CAL + 0x14) == 0)
		return 0;
	k = os_rec_find_freq(R32(p + DEV_BAND), R8(p + DEV_CHANNEL), 0);
	if (k == 0xFF)
		k = 1;
	sb = CAL_PASSES + 32 * k;
	s2 = CAL_PASSES + 0xE0 + 32 * k;
	for (r = 0; r < 2; r++) {
		for (c = 0; c < 4; c++) {
			h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PASSES + 2 * c) - r, R8(sb + 8 * h + 4 * r + c));
			h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PASSES_2 + 2 * c) - r, R8(s2 + 8 * h + 4 * r + c));
		}
	}
	return 2;
}

/* ------------------------------------------------------------------ 0x3DD04 */
/* stock 0x3DD04: a visit of our own, of kind 2 (spectral measure), of the priority a, for ms; nobody calls it. Returns 1, or 0 without the rings or without a
 * free record. */
uint32_t os_visit_own(uint32_t a, uint32_t ms)
{
	uint32_t n, q, last;

	if (R32(R32(OFFCHAN_SLOT) + VRG_ON) == 0)
		return 0;
	n = os_list_pop(OFFCHAN_FREE);
	if (n == 0)
		return 0;
	os_memset_std((uint8_t *)(n + VIS_FROM_HOST), 0, 0x38);
	R8(n + VIS_KIND) = 2;
	R8(n + VIS_QUEUE) = (uint8_t)a;
	R32(n + VIS_MS) = ms;
	q = OFFCHAN_QUEUES + VQU_SIZE * (a & 0xFF) + 4;
	if (R32(q + VQU_COUNT) != 0) {
		last = R32(q + VQU_LAST);
		R32(last + VIS_NEXT) = n;
		R32(n + VIS_PREVIOUS) = R32(q + VQU_LAST);
		R32(q + VQU_LAST) = n;
		R32(n + VIS_NEXT) = 0;
	} else {
		R32(q + VQU_FIRST) = n;
		R32(q + VQU_LAST) = n;
		R32(n + VIS_NEXT) = 0;
		R32(R32(q + VQU_FIRST) + VIS_PREVIOUS) = 0;
	}
	R32(q + VQU_COUNT) = R32(q + VQU_COUNT) + 1;
	R32(OFFCHAN_WAITING) = R32(OFFCHAN_WAITING) + 1;
	return 1;
}

/* ------------------------------------------------------------------ 0xD4802300 */
/* stock 0xD4802300 (D48 image): the first of the five NODE_SLOTS whose node is ready (N_PRIO 2): it is returned, and unless a = 0 it leaves its slot, where the next one
 * follows.
 * A node that is not ready while the next one is, is a fault: the stock is told (0xD48023C4, 0xD480B1D4) and the search goes on. Returns 0 when there is none. */
uint32_t os_node_chk(uint32_t a)
{
	uint32_t k, n, s, x;

	for (k = 0; k < 5; k++) {
		s = NODE_SCHED + 4 * k;
		n = R32(s + (NODE_SLOTS - NODE_SCHED));
		if (n == 0)
			continue;
		if (R8(n + 0x10) == 2) {
			if (a == 0)
				return n;
			x = R32(n + 0x24);
			R32(s + (NODE_SLOTS - NODE_SCHED)) = x;
			if (x == 0)
				R32(s + (NODE_SLOT_LASTS - NODE_SCHED)) = 0;
			return n;
		}
		if (R32(s + (NODE_SLOT_LASTS - NODE_SCHED)) == n)
			continue;
		if (R8(R32(n + 0x24) + 0x10) == 2) {
			((g2_t)os_trace)(0xD48023C4, 2);
			STOCK(AT_GIVE_UP_2, g0_t)();
		}
	}
	return 0;
}

/* ------------------------------------------------------------------ 0xD4807B60 */
/* stock 0xD4807B60 (D48 image, a, b): the unit u = the byte OWN_ADDR_OF + a (0xFF = none: returns a).  Else os_iface_off(u); the six bytes of the
 * unit's rows (OWN_ADDRS + u + 4 + 0x40 * k and + 0x24 + 0x40 * k, k = 0..2) are compared with the six bytes at b (the Thumb memcmp 0xD480A6DC); when
 * they are equal the same six bytes are cleared (the result is then the address after the last row, OWN_ADDRS + u + 0xA4).  The byte OWN_ADDR_OF + a
 * takes a.  Returns the comparison result (or that address). */
uint32_t os_iface_remove(uint32_t a, uint32_t b)
{
	uint32_t u = R8(OWN_ADDR_OF + a), base, r, k;
	uint8_t buf[8] __attribute__((aligned(4)));

	if (u == 0xFF)
		return a;
	os_iface_off(u);
	base = OWN_ADDRS + u;
	for (k = 0; k < 3; k++) {
		R8((uintptr_t)buf + 2 * k) = R8(base + 4 + 0x40 * k);
		R8((uintptr_t)buf + 2 * k + 1) = R8(base + 0x24 + 0x40 * k);
	}
	r = THUMB(AT_MEMCMP_LIB, g3_t)(b, (uint32_t)(uintptr_t)buf, 6);
	if (r == 0) {
		for (k = 0; k < 3; k++) {
			R8(base + 4 + 0x40 * k) = 0;
			R8(base + 0x24 + 0x40 * k) = 0;
		}
		r = base + 0xA4;
	}
	R8(OWN_ADDR_OF + a) = (uint8_t)a;
	return r;
}

/* ---- the rate that the host fixes, and the reading of the accounting ring */

/* stock 0x35664: the host says who chooses the rates (RATE_MODE, the word p + 8), with the word v at p + 0xC: 2 = all the units at the rate v of the table of
 * their station, 3 = all at the rate word v, 4 = the station p + 0x10 at
 * the rate word v (RATE_FIXED if it is not there), any other = the firmware. Returns the last word stored. */
uint32_t os_rate_mode_cmd(uint32_t p)
{
	uint32_t t = u32(p + 8), e, v;

	R32(RATE_MODE) = t;
	if (t == 2) {
		v = u32(p + 0xC);
		R32(RATE_FIXED_INDEX) = v;
		return v;
	}
	if (t == 3) {
		v = u32(p + 0xC);
		R32(RATE_FIXED) = v;
		return v;
	}
	if (t == 4) {
		e = STA(u32(p + 0x10));
		v = R32(e + ASSOC_STA) ? u32(p + 0xC) : R32(RATE_FIXED);
		R32(e + ASSOC_RATE) = v;
		return v;
	}
	R32(RATE_MODE) = 1;
	return 1;
}

/* stock 0x3EDF8: a copy of os_acnt_push is over: HOST_ACNT_WRITE and ACNT_READ move by its length, and go back to the start at the end of their rings; the host is told
 * (REG_ACNT_HEAD, interrupt 0x1000).
 * When records were lost meanwhile (ACNT_LOST), one more record, of the code 2, tells how many: a record never crosses a page of 4 KB, so that the rest of the page is
 * given away first (code 1). When the ring is full again it goes to ACNT_SPARE. Returns ACNT_READ, or what is left in ACNT_LOST. */
uint32_t os_acnt_sent(void)
{
	uint32_t a = R32(HOST_ACNT_SENDING), n = R32(HOST_ACNT_WRITE) + a, rd = a + R32(ACNT_READ), w, s7, s6, p, q, r;

	if (R32(HOST_ACNT_SIZE) == n)
		n = 0;
	if (R32(ACNT_END) == rd)
		rd = R32(ACNT_START);
	R32(REG_ACNT_HEAD) = n;
	R32(REG_HOST_IRQ) = 0x1000;
	R32(HOST_ACNT_WRITE) = n;
	R32(HOST_ACNT_SENDING) = 0;
	w = R32(ACNT_LOST);
	if (!w) {
		R32(ACNT_READ) = rd;
		return rd;
	}
	s7 = cpsr_read();
	cpsr_write_c(s7 | 0xC0);
	s6 = cpsr_read();
	R32(ACNT_READ) = rd;
	R32(ACNT_LOST) = 0;
	cpsr_write_c(s6 | 0xC0);
	p = R32(ACNT_WRITE);
	for (;;) {
		q = p + 12;
		r = R32(ACNT_READ);
		if (r > p && r <= q)
			goto full;
		if (!((p ^ q) >> 12)) {
			R16(p + ACN_CODE) = 0;
			R8(p + ACN_WORDS) = 3;
			R32(p + ACN_TIME) = R32(CLOCK_US);
			R32(ACNT_WRITE) = q;
			break;
		}
		R16(p + ACN_CODE) = 1;
		R8(p + ACN_WORDS) = (0x1000 - p) >> 2;
		R32(p + ACN_TIME) = R32(CLOCK_US);
		p = (p & ~0xFFFu) + 0x1000;
		if (R32(ACNT_END) > p)
			continue;
		p = R32(ACNT_START);
		if (R32(ACNT_READ) > p)
			continue;
full:
		R32(ACNT_LOST) = R32(ACNT_LOST) + 1;
		p = R32(ACNT_SPARE);
		break;
	}
	cpsr_write_c(s6);
	R32(p + ACN_VALUE) = w;
	R8(p + ACN_DETAIL) = 0;
	R16(p + ACN_CODE) = 2;
	r = R32(ACNT_LOST);
	if (r)
		R32(ACNT_LOST) = w;
	cpsr_write_c(s7);
	return r;
}
