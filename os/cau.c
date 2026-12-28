/* cau.c - tables of the CAU converters */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ------------------------------------------------------------------ 0x294C0 */
/* stock 0x294C0: the record r of the table STA_ROWS (261 * 32 bytes per index = (halfword +0x18 of p) * 8 + 0x80 + c) is
 * limited by os_queue_limit(r, (a >> 2) & 7, b & 0xFF, mask, lim, len) where the mask is (1 << (13 + n)) - 4 (n = e & 7 when e is
 * set, else a & 3), lim = (d != 0 ? (e != 0 ? (f limited to 0x2CBE) >> 6 & 0xFF : 0x3B) : 1) limited to the word AMSDU_LIMIT and len = f limited
 * to 0x2CBE (e set) / 0xEFE; when the byte +0x26 of p is set lim / len come from the byte +0x40 / halfword +0x42 of r.  Returns its result. */
uint32_t os_queue_limit_call(const uint8_t *p, uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f)
{
	uint32_t r = R32(STA_ROWS) + TXQ_SIZE * (8 * R16((uintptr_t)p + 0x18) + 0x80 + c);
	uint32_t lim, len, m, t;

	if (e != 0) {
		len = f >= 0x2CBE ? 0x2CBE : f;
		len = (uint16_t)len;
		m = (1u << ((e & 7) + 13)) - 4;
		lim = d != 0 ? (len >> 6) & 0xFF : 1;
	} else {
		len = 0xEFE;
		m = (1u << ((a & 3) + 13)) - 4;
		lim = d != 0 ? 0x3B : 1;
	}
	if (R8((uintptr_t)p + 0x26) != 0) {
		lim = R8(r + TXQ_AMSDU_MAX);
		len = R16(r + TXQ_MPDU_BYTES);
	}
	t = R32(AMSDU_LIMIT);
	if (lim > t)
		lim = t & 0xFF;
	return os_queue_limit(r, (a >> 2) & 7, b & 0xFF, m, lim, len);
}

/* ------------------------------------------------------------------ 0x1FC34 */
/* stock 0x1FC34: write the CAU entries from the request-code tables: for k = 0..2, j = 0..9 the word
 * ee38(j, 0, k) | ee38(j, 1, k) << 8 | ee38(j, 4, k) << 16 goes to the entry 16 * k + j (os_cau_xfer(entry, 0, &w, 1)); then for j = 0..0x20
 * the word edfc(j, 0) | edfc(j, 1) << 8 goes to the entry 0x40 + j.  A transfer that returns 0 stops the sequence with 0; else 1. */
uint32_t os_cau_fill(void)
{
	uint32_t j, k, w, a, b, c;

	for (k = 0; k < 3; k++) {
		for (j = 0; j < 10; j++) {
			a = os_req_code_kind2(j, 1, k);
			b = os_req_code_kind2(j, 4, k);
			c = os_req_code_kind2(j, 0, k);
			w = c | (a << 8) | (b << 16);
			if (os_cau_xfer(16 * k + j, 0, &w, 1) == 0)
				return 0;
		}
	}
	for (j = 0; j < 0x21; j++) {
		a = os_req_code_kind1(j, 1);
		c = os_req_code_kind1(j, 0);
		w = c | (a << 8);
		if (os_cau_xfer(0x40 + j, 0, &w, 1) == 0)
			return 0;
	}
	return 1;
}

/* ------------------------------------------------------------------ 0x43D80 */
/* stock 0x43D80: a = the map of the transmit chains in use (RATE_CHAINS); the rate words of TRIED_RATES get theirs. Returns 1. */
uint32_t os_tried_rates_chains(uint32_t a)
{
	uint32_t i, h;

	R8(RATE_CHAINS) = (uint8_t)a;
	for (i = 0; i < 2; i++) {
		h = R16(TRIED_RATES_2 + 8 * i);
		R8(TRIED_RATES_2 + 8 * i + 3) = (uint8_t)os_chains_choose(h & 3, (h >> 8) & 0x7F);
	}
	for (i = 0; i < 4; i++)
		R8(TRIED_RATES + RCE_SIZE * i + RCE_CHAINS) = R8(RATE_CHAINS);
	return 1;
}

/* ------------------------------------------------------------------ 0xD480495C */
/* stock 0xD480495C (D48 image): the four register pairs (a, b) = the bytes 2 / 6 / 0xA of the table CAL_SERIAL and 0xE bytes
 * further (by the mode byte CFG_WIDTH = 0 / 6 / other) are written, one by one, as the registers 0xA4A + n * 0x100 = a + b
 * (os_reg_write).  Returns the result of the last write. */
uint32_t os_reg_pairs(void)
{
	const uint32_t t = CAL_SERIAL;
	uint32_t m = R8(CFG_WIDTH), x, y, n, r = 0;

	if (m == 6) {
		x = t + 0xA;
		y = t + 0xE + 0xA;
	} else if (m == 0) {
		x = t + 2;
		y = t + 0xE + 2;
	} else {
		x = t + 6;
		y = t + 0xE + 6;
	}
	for (n = 0; n < 4; n++)
		r = os_reg_write(0xA4A + (n << 8), R8(x + n) + R8(y + n));
	return r;
}

/* ------------------------------------------------------------------ 0x39C2C */
/* stock 0x39C2C: the element ERP of the beacons gets erp (bit 1: an 802.11b station is near, the others must protect their frames). With `slots`, the length
 * of a slot follows: 20 us then,
 * else 9; the interface n says it in APB_CAPABILITY_1, and os_access_waits_set puts it in the registers. Returns what os_irq_mask_a_set gives. */
uint32_t os_erp_set(uint32_t n, uint32_t erp, uint32_t slots)
{
	const uint32_t b = BSS_PARAMS(n);
	uint32_t v;

	R32(BCN_ERP) = erp;
	if (slots != 0) {
		R32(BCN_CHANGED + 4 * n) = b;
		v = R8(b + APB_CAPABILITY_1);
		if ((erp & 2) != 0) {
			R8(b + APB_CAPABILITY_1) = (uint8_t)(v & ~4u);
			R32(SLOT_US) = 20;
		} else {
			R8(b + APB_CAPABILITY_1) = (uint8_t)(v | 4);
			R32(SLOT_US) = 9;
		}
		os_access_waits_set((const uint32_t *)DEV_STATE);
	}
	R32(BCN_CHANGED + 4 * n) = b;
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* ------------------------------------------------------------------ 0xD4800454 */
/* stock 0xD4800454 (D48 image): the 64-bit value (latch word REG_CLOCK_HIGH : counter CLOCK_US, read as os_latch_read does:
 * the latch twice around the counter, again when it changed) plus a 64-bit 0 is copied to p + 8 (8 bytes,
 * os_memcpy).  Returns p + 0xF, the stock r0 after the copy. */
uint32_t os_cmd_clock_read(uint32_t p)
{
	uint32_t a, lo, b, hi, v[2];

	(void)R32(p + 4);
	a = R32(REG_CLOCK_HIGH);
	lo = R32(CLOCK_US);
	b = R32(REG_CLOCK_HIGH);
	hi = a;
	if (a != b) {
		hi = R32(REG_CLOCK_HIGH);
		lo = R32(CLOCK_US);
	}
	v[0] = lo;
	v[1] = hi;
	os_memcpy((uint8_t *)(uintptr_t)(p + 8), (const uint8_t *)v, 8);
	return p + 0xF;
}

/* ------------------------------------------------------------------ 0x1FB94 */
/* stock 0x1FB94: send the 30 records of 12 bytes at CAU_VALUES (command a = 0x10 * n + k, n = 0..2, k = 0..9) and then the 33 records
 * of the table CAU_VALUES + 0x168 (command 0x40 + i) through os_cau_xfer(command, 1, record, 3); a transfer that does not read
 * back returns 0.  Returns 1.*/
uint32_t os_cau_load(void)
{
	uint32_t r7 = CAU_VALUES, r8 = CAU_VALUES + 0x168, n, k, i, r6, r5;

	for (n = 0; n < 3; n++) {
		r6 = n << 4;
		for (k = 0; k < 10; k++, r7 += 12, r6++)
			if (os_cau_xfer(r6, 1, (const uint32_t *)(uintptr_t)r7, 3) == 0)
				return 0;
	}
	r5 = 0x40;
	for (i = 0; i < 0x21; i++, r8 += 12, r5++)
		if (os_cau_xfer(r5, 1, (const uint32_t *)(uintptr_t)r8, 3) == 0)
			return 0;
	return 1;
}

/* step wrap1: wait n us. More than most is a beacon that was due in the past, as when the radio sends none: nothing to wait for. The stock compares two values of
 * the clock, which goes back to zero every 71 min 35 s: with a beacon due before that and none since, it waited here for as long again, and nothing answered the
 * host any more */
static void beacon_wait(uint32_t n, uint32_t most)
{
	uint32_t t0 = R32(CLOCK_US);

	if (n <= most)
		while (R32(CLOCK_US) - t0 < n)
			;
}

/* ------------------------------------------------------------------ 0xD4807D98 */
/* stock 0xD4807D98 (D48 image): no more beacons, until os_beacons_release: REG_BEACON_MAP is kept and cleared, then wait until the slot after the next one has come
 * (2.5 ms more when the next is
 * that near), so that no beacon is on its way. Returns what the mutex gives. */
uint32_t os_beacons_hold(void)
{
	const uint32_t lock = BCN_LOCK;
	uint32_t end, t, s, rg, kept, next, slot, near, map;

	(void)TX2(ROM_MUTEX_GET)(lock, 0xFFFFFFFFu);
	if (R32(BCN_STOPPED) == 0) {
		t = MAC_REGS + 0x1000;
		rg = t - 0x1000;
		map = R32(REG_BEACON_MAP);
		R32(BCN_MAP_KEPT) = map;
		R32(REG_BEACON_MAP) = 0;
		kept = R32(rg + 0x2D0);
		end = R32(rg + 0x2D0);
		R32(rg + 0x2D0) = end | 0x30000;
		s = REG_BEACON_NEXT;
		next = R32(s);
		slot = R32(REG_BEACON_INTERVAL);
		end = R32(s);
		near = R32(CLOCK_US);
		near = end - near;
		end = next + ((slot & 0xFFFF) << 10);
		if (near < 2500)
			end += 2500;
		beacon_wait(end - R32(CLOCK_US), 2 * ((slot & 0xFFFF) << 10) + 2500);
		R32(rg + 0x2D0) = kept;
		R32(BCN_STOPPED) = 1;
	}
	return TX1(ROM_MUTEX_PUT)(lock);
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x4454C, 112 B: 0x70 bytes copied to the stack beside BOARD_86_RATES_2 (8-halfword entries) */
const uint16_t radio_rows_4454c[56] NAMED(0x4454C) = {
	0x0001, 0x01A0, 0x01C0, 0x01A8, 0x0002, 0x0198, 0x01C0, 0x01A4, 0x0003, 0x0194, 0x01C0, 0x019C,
	0x0004, 0x0190, 0x01C0, 0x0198, 0x0005, 0x0188, 0x01C0, 0x0194, 0x0006, 0x0188, 0x01C0, 0x018C,
	0x0007, 0x0188, 0x01C0, 0x0188, 0x0008, 0x0180, 0x01C4, 0x0180, 0x0009, 0x0180, 0x01C0, 0x0178,
	0x000A, 0x017C, 0x01C0, 0x0174, 0x000B, 0x0170, 0x01C0, 0x0170, 0x000C, 0x0170, 0x01C4, 0x0168,
	0x000D, 0x016C, 0x01C8, 0x0168, 0x000E, 0x016C, 0x01C8, 0x0168
};
/* 0x47AD8, 8 B: the 8 bytes of a record */
const uint32_t rec_t0_47ad8[2] NAMED(0x47AD8) = {
	0x03000500, 0x00000055
};
/* 0x47AE0, 16 B: halfwords picked by the index, pass 1 */
const uint16_t tab_47ae0[8] NAMED(0x47AE0) = {
	0x0005, 0x0007, 0x0008, 0x0009, 0x000A, 0x000B, 0x000C, 0x000C
};
/* 0x47AF0, 20 B: halfwords picked by the index, pass 2 */
const uint16_t tab_47af0[10] NAMED(0x47AF0) = {
	0x0005, 0x0007, 0x0008, 0x0009, 0x000A, 0x000B, 0x000C, 0x000C, 0x000C, 0x000C
};

#define T0 0x47AD8u
#define TS (T0 + 8)
#define TB (TS + 0x24)
#define TF 0x47AF0u

struct cau_rec {
	uint32_t w0, w1, self;
	uint16_t o1, o2;
};

/* the byte 3 of w0 takes the answer of the status byte service, replaced by the word TM + 4 when the byte is 7, the word TM is 1 / 3 / 5 and the field f is 5 or more */
static inline __attribute__((always_inline)) uint32_t status_byte(uint32_t f)
{
	uint32_t r0 = os_tx_chains(), x;

	if (r0 == 7) {
		x = R32(CHAINS_CHOICE);
		if (x == 1 || x == 3 || x == 5) {
			if (f >= 5)
				r0 = R32(CHAINS_CHOSEN);
		}
	}
	return r0;
}

/* ------------------------------------------------------------------ 0x1F95C */
/* stock 0x1F95C (no argument): sends 132 + 240 two-word records through os_cau_xfer(i, 2, record, 2), stopping with 0 at the first transfer that
 * fails (1 when all pass).  A record is made of the 8 bytes at 0x47AD8 with: byte 1 (7 bits at bit 8) = the byte table 0x47B04 [2 * the halfword of the
 * table 0x47AE0 / 0x47AF0 picked by the index], a 2-bit field at bit 4, the byte 3 = the status byte, bits 16..21 = a code (0x1B or 0x1A + field, else
 * os_rate_code of the byte 1 << 8), and in the second word the 4-bit byte-1 value twice.  Pass 1: i = 0..0x83, index (i >> 2) & 7 of the table
 * 0x47AE0, field (i & 3) > 1.  Pass 2: i = 0x100 + 128 * k + j (k = 0..2, j = 0..0x4F), index ((i >> 3) & 0xF) + k (at most 9) of the table 0x47AF0, field
 * (i >> 1) & 3. */
uint32_t os_cau_tab(void)
{
	struct cau_rec s;
	uint16_t o1, o2;
	uint32_t i, k, j, f, h, v, r0, w;

	s.self = (uint32_t)(uintptr_t)&s;
	for (i = 0; i < 0x84; i++) {
		s.w0 = R32(T0);
		s.w1 = R32(T0 + 4);
		f = (i & 3) > 1;
		h = R16(TS + 2 * ((i >> 2) & 7));
		v = R8(TB + 2 * h);
		s.w0 = bfi(s.w0, v, 8, 7);
		s.w0 = bfi(s.w0, f, 4, 2);
		r0 = status_byte((s.w0 >> 8) & 0x7F);
		s.w0 = bfi(s.w0, r0, 24, 8);
		v = (s.w0 >> 8) & 0x7F;
		s.w1 = bfi(s.w1, v, 0, 4);
		s.w1 = bfi(s.w1, v, 4, 4);
		if (f)
			s.w0 = (s.w0 & ~0x3F0000u) + 0x1B0000;
		else
			s.w0 = bfi(s.w0, os_rate_code(v << 8, &o1, &o2), 16, 6);
		if (os_cau_xfer(i, 2, &s.w0, 2) == 0)
			return 0;
	}
	for (k = 0; k < 3; k++) {
		i = 0x100 + (k << 7);
		for (j = 0; j < 0x50; j++, i++) {
			f = ((i >> 3) & 0xF) + k;
			f &= 0xFFFF;
			s.w0 = R32(T0);
			s.w1 = R32(T0 + 4);
			if (f > 9)
				f = 9;
			h = R16(TF + 2 * f);
			v = R8(TB + 2 * h);
			s.w0 = bfi(s.w0, v, 8, 7);
			w = (i >> 1) & 3;
			s.w0 = bfi(s.w0, w, 4, 2);
			r0 = status_byte(f);
			s.w0 = bfi(s.w0, r0, 24, 8);
			if (w) {
				s.w0 = bfi(s.w0, w + 0x1A, 16, 6);
			} else {
				v = (s.w0 >> 8) & 0x7F;
				s.w0 = bfi(s.w0, os_rate_code(v << 8, &o1, &o2), 16, 6);
			}
			v = (s.w0 >> 8) & 0x7F;
			s.w1 = bfi(s.w1, v, 0, 4);
			s.w1 = bfi(s.w1, v, 4, 4);
			if (os_cau_xfer(i, 2, &s.w0, 2) == 0)
				return 0;
		}
	}
	return 1;
}

/* ------------------------------------------------------------------ 0x326C */

/* copy of the four halfwords at s to d, by halfword (stock inlines it for the first record of a table) */
static inline __attribute__((always_inline)) void copy4h(uint32_t d, uint32_t s)
{
	R16(d + 8) = R16(s);
	R16(d + 0xA) = R16(s + 2);
	R16(d + 0xC) = R16(s + 4);
	R16(d + 0xE) = R16(s + 6);
}

/* stock 0x326C: the times on the air of the band, then the table of the synthesizer words of the channels: RETUNE_2GHZ at 2.4 GHz (14 entries of 4 halfwords,
 * the first one the channel),
 * RETUNE_5GHZ at 5 GHz (37). The three words of a channel come from the flash (from 0x2B40 on, when 0x2B3C reads 0xBC), or from the stock tables BOARD_86_RATES and
 * BOARD_86_RATES_2 for the board 0x86.
 * The 150 bytes from CHAN_LINES are cleared. */
void os_band_times(void)
{
	uint32_t r0, r1, r5, r7, r4, n, base, w, t, sb, r6, r8, sp0, sl;
	uint32_t buf[(0xC0 + 0x70) / 4];

	R32(MAC_REGS + 0x868) = R32(MAC_REGS + 0x868) | 3 | 0x20004;
	R32(MAC_REGS + 0x874) = 1;
	if (R16(CFG_BAND) == 2) {
		R16(AIR_SLOT) = 20;
		R16(AIR_SIFS) = 10;
		R16(AIR_94) = 3;
		R16(AIR_SLOWEST_ACK) = 314;
		R8(CFG_SIGNAL_US) = 6;
	} else {
		R16(AIR_SLOT) = 9;
		R16(AIR_SIFS) = 16;
		R16(AIR_94) = 5;
		R16(AIR_SLOWEST_ACK) = 60;
		R8(CFG_SIGNAL_US) = 0;
	}
	R8(CFG_SIFS) = R8(AIR_SIFS);
	R16(CFG_CLEARED_88) = 0;
	R32(TEST_CW_MIN) = 3;
	R32(TEST_CW_MAX) = 7;
	R32(TEST_AIFS) = 25;
	os_timing(0);
	r0 = os_flash_read_byte(0x2B3C);
	sl = RETUNE_2GHZ - 0x128;
	if (r0 == 0xBC) {
		n = R16(CFG_BAND) != 2 ? 0x25 : 0xE;
		r5 = 0x2B40;
		for (r7 = 0; r7 < n;) {
			for (r4 = 0; r4 < 3;) {
				r1 = r5 + 1;
				r0 = r5;
				r5 = r1 & 0xFFFF;
				r8 = os_flash_read_byte(r0);
				r1 = r5 + 1;
				r0 = r5;
				r5 = r1 & 0xFFFF;
				r0 = os_flash_read_byte(r0);
				w = r8 | (r0 << 8);
				base = R16(CFG_BAND) == 2 ? RETUNE_2GHZ + r7 * 8 : sl + r7 * 8;
				R16(base + r4 * 2 + 2) = w;
				r4 = (r4 + 1) & 0xFF;
			}
			r7 = (r7 + 1) & 0xFF;
		}
	} else if (R32(BOARD_KIND) == 0x86) {
		sp0 = (uint32_t)(uintptr_t)buf;
		os_memmove_lib((uint8_t *)(uintptr_t)(sp0 + 0xC0), (const uint8_t *)(uintptr_t)BOARD_86_RATES, 0x70);
		os_memmove_lib((uint8_t *)(uintptr_t)sp0, (const uint8_t *)(uintptr_t)BOARD_86_RATES_2, 0xC0);
		sb = BOARD_STATE;
		r4 = sp0 + 0xB8;
		r6 = RETUNE_2GHZ - 8;
		r8 = sp0 - 8;
		r7 = sl - 8;
		t = R8(sb + 6);
		n = t != 2 ? 0x25 : 0xE;
		if (n & 1) {
			if (t == 2)
				copy4h(r6, sp0 + 0xC0);
			else
				copy4h(r7, sp0);
			r4 += 8;
			r6 += 8;
			r8 += 8;
			r7 += 8;
		}
		for (r5 = n >> 1; r5 != 0; r5--) {
			if (R8(sb + 6) == 2)
				copy4h(r6, r4 + 8);
			else
				os_copy8h((uint16_t *)(uintptr_t)(r7 + 8), (const uint16_t *)(uintptr_t)(r8 + 8));
			if (R8(sb + 6) == 2)
				os_copy8h((uint16_t *)(uintptr_t)(r6 + 0x10), (const uint16_t *)(uintptr_t)(r4 + 0x10));
			else
				os_copy8h((uint16_t *)(uintptr_t)(r7 + 0x10), (const uint16_t *)(uintptr_t)(r8 + 0x10));
			r4 += 0x10;
			r6 += 0x10;
			r8 += 0x10;
			r7 += 0x10;
		}
	}
	for (r1 = 0; r1 < 150; r1++)
		R8(CHAN_LINES + r1) = 0;
}

/* stock 0x29464: with the IRQs and FIQs masked, flag the slot of the table STA_ROWS whose 8352-byte row is
 * n + 8 * (halfword +0x18 of the record p) + 0x80 (byte +0x3B = 1); unless the byte +0x26 of p is set, also store v
 * there (halfword +0x42) and its bits 6..13 (byte +0x40).  Returns the byte +0x26, or the bits stored. */
uint32_t os_slot_flag(const uint8_t *p, uint32_t n, uint32_t v)
{
	const uint32_t pp = (uint32_t)(uintptr_t)p;
	const uint32_t r = R32(STA_ROWS) + TXQ_SIZE * (n + 0x80 + 8 * R16(pp + STN_NUMBER));
	uint32_t o, ret;

	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	R8(r + TXQ_AMPDU_MAX) = 1;
	ret = R8(pp + STN_AMSDU_SET);
	if (ret == 0) {
		R16(r + TXQ_MPDU_BYTES) = (uint16_t)v;
		ret = (v >> 6) & 0xFF;
		R8(r + TXQ_AMSDU_MAX) = (uint8_t)ret;
	}
	cpsr_write_c(o);
	return ret;
}

/* stock 0xD4806474 (D48 image): write the n (0..3) words w[0..n-1] to the data registers REG_CAU_LOW / REG_CAU_HIGH
 * (pairs: even words to the first, odd words to the second, the odd count first), start the write command a | channel << 18
 * (bit 17) and the read command (bit 16) through the busy-polled register REG_CAU_CMD, read the words back and compare
 * them with w.  Returns 1 when they are identical (always for n = 0), else 0. */
uint32_t os_cau_xfer(uint32_t a, uint32_t ch, const uint32_t *w, uint32_t n)
{
	const uint32_t ctl = REG_CAU_CMD, d0 = REG_CAU_LOW, d1 = d0 | (d0 >> 29);
	uint32_t buf[3], i;

	while (R32(ctl) & 0x80000000u)
		;
	n &= 3;
	if (n != 0) {
		i = n & 1;
		if (i)
			R32(d0) = w[0];
		for (; i < n; i += 2) {
			R32(d0 + 4 * i) = w[i];
			R32(d1 + 4 * i) = w[i + 1];
		}
	}
	R32(ctl) = a | ((ch & 3) << 18) | 0x20000;
	while (R32(ctl) & 0x80000000u)
		;
	while (R32(ctl) & 0x80000000u)
		;
	R32(ctl) = a | ((ch & 3) << 18) | 0x10000;
	while (R32(ctl) & 0x80000000u)
		;
	if (n != 0) {
		i = n & 1;
		if (i)
			buf[0] = R32(d0);
		for (; i < n; i += 2) {
			buf[i] = R32(d0 + 4 * i);
			buf[i + 1] = R32(d1 + 4 * i);
		}
	}
	for (i = 0; i < n; i++)
		if (buf[i] != w[i])
			return 0;
	return 1;
}
