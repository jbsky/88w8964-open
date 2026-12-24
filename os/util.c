/* util.c - searches, lists, copies, waits */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "access.h"
#include "os.h"
#include "mem_pool.h"

/* stock 0xD6E0: software delay of n units, a loop of n + 1 passes (the counter is kept in a stack word, as the stock does:
 * volatile), 20 times longer when the word CLOCKS_DOWN is zero.  Returns 0. */
uint32_t os_delay(uint32_t n)
{
	volatile uint32_t t __attribute__((unused));
	uint32_t o, r;

	if (R32(CLOCKS_DOWN) == 0) {
		n = n * 20;
	}
	t = n;
	for (;;) {
		o = n;
		r = o - 1;
		if (o != 0)
			n = r;
		t = r;
		if (o == 0)
			break;
	}
	return n;
}

/* stock 0x2784: busy-wait until the free-running counter at CLOCK_US advanced by n ticks. */
uint32_t os_tick_wait(uint32_t n)
{
	uint32_t t0 = R32(CLOCK_US);

	while (R32(CLOCK_US) - t0 < n)
		;
	return n;
}

/* ------------------------------------------------------------------ 0x2D44 */
/* stock 0x2D44: or x into the mask word at TICK_STATE, publish (mask & 0x4001A2) in the REG_INTR_ENABLE
 * register; returns the new mask. */
uint32_t os_mask_or(uint32_t x)
{
	uint32_t m = x | R32(TICK_STATE);

	R32(TICK_STATE) = m;
	R32(REG_INTR_ENABLE) = m & 0x4001A2;
	return m;
}

/* stock 0x7C30: apply a list of {reg, value} 16-bit pairs (terminated by 0xFF,0xFF) to the bank
 * at RADIO_REGS, when the write flag is set. */
void os_bank_load(const uint16_t *p)
{
	if (R32(IO_WRITE_ON) == 0)
		return;
	for (;;) {
		uint32_t r = *p++;
		uint32_t v = *p++;

		if (r == 0xFF && v == 0xFF)
			break;
		R32(RADIO_REGS + 4 * r) = v;
	}
}

/* stock 0x1D508: once (byte flag ONCE_DONE): set bits 6-7 of REG_PINS_MODE, clear bit 11 of
 * REG_PINS_IN. */
void os_once_cfg(void)
{
	if (R8(ONCE_DONE) == 1)
		return;
	R32(REG_PINS_MODE) = R32(REG_PINS_MODE) | 0xC0;
	R32(REG_PINS_IN) = R32(REG_PINS_IN) & ~0x800u;
	R8(ONCE_DONE) = 1;
}

/* ------------------------------------------------------------------ 0x68F8 */
/* stock 0x68F8: write the pair (a, b) to the TRACE_START_COPY/114 registers, a again to TRACE_WRITE_COPY,
 * and keep a copy {a, b, a} at TRACE_START. */
void os_pair_set(uint32_t a, uint32_t b)
{
	R32(TRACE_START_COPY) = a;
	R32(TRACE_END_COPY) = b;
	R32(TRACE_WRITE_COPY) = a;
	R32(TRACE_RING) = a;
	R32(TRACE_END) = b;
	R32(TRACE_WRITE) = a;
}

/* ------------------------------------------------------------------ 0x275C, 0x2784 */
/* stock 0x275C: read the REG_CLOCK_HIGH latch twice around a read of CLOCK_US, re-read both when
 * the latch changed; returns the last value of CLOCK_US. */
uint32_t os_latch_read(void)
{
	uint32_t a = R32(REG_CLOCK_HIGH);
	uint32_t r = R32(CLOCK_US);
	uint32_t b = R32(REG_CLOCK_HIGH);

	if (a != b) {
		(void)R32(REG_CLOCK_HIGH);
		r = R32(CLOCK_US);
	}
	return r;
}

/* unsigned division of the boot ROM (quotient in r0), the same routine the stock code calls */
#define ROM_UDIV(n, d) (STOCK(ROM_DIVIDE, uint32_t (*)(uint32_t, uint32_t))((n), (d)))

/* ------------------------------------------------------------------ 0x10788, 0x10CD8 */
/* stock 0x10788: matrix cell store.  a < 7 selects the row group, flag bit a of byte b at
 * CAL_45 + 0x2A0; the 8-byte cell at base + 96a + 24b + 8c receives *p (two words, little endian).
 * Returns 1, or 0 when a >= 7. */
uint32_t os_cell_put_96(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c)
{
	const uint32_t base = CAL_45;
	uint32_t cell, v0, v1;

	if (a >= 7)
		return 0;
	R8(base + b + 0x2A0) |= (uint8_t)(1u << a);
	cell = base + 96 * a + 24 * b + 8 * c;
	v0 = p[0];
	v1 = p[1];
	R8(cell) = (uint8_t)v0;
	R8(cell + 1) = (uint8_t)(v0 >> 8);
	R8(cell + 2) = (uint8_t)(v0 >> 16);
	R8(cell + 3) = (uint8_t)(v0 >> 24);
	R8(cell + 4) = (uint8_t)v1;
	R8(cell + 5) = (uint8_t)(v1 >> 8);
	R8(cell + 6) = (uint8_t)(v1 >> 16);
	R8(cell + 7) = (uint8_t)(v1 >> 24);
	return 1;
}

/* stock 0x10CD8: cell at CAL_55 + 64a + 16b + 4c + 8 receives *p (4 bytes); flag bit a of byte
 * (4b + c) at +0x1C8; then byte b of the table receives *e5 and byte b + 4 receives *e6.
 * Returns 1, or 0 when a >= 7. */
uint32_t os_cell_put_64_ext(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c,
			   const uint8_t *e5, const uint8_t *e6)
{
	const uint32_t base = CAL_55;
	uint32_t cell, v;

	if (a >= 7)
		return 0;
	R8(base + 4 * b + c + 0x1C8) |= (uint8_t)(1u << a);
	cell = base + 64 * a + 16 * b + 4 * c;
	v = *p;
	R8(cell + 8) = (uint8_t)v;
	R8(cell + 9) = (uint8_t)(v >> 8);
	R8(cell + 10) = (uint8_t)(v >> 16);
	R8(cell + 11) = (uint8_t)(v >> 24);
	R8(base + b) = *(volatile const uint8_t *)e5;
	R8(base + b + 4) = *(volatile const uint8_t *)e6;
	return 1;
}

/* ------------------------------------------------------------------ 0x3D71C */
/* stock 0x3D71C: an answer for the host in the ring of the visits: a = VIS_TAG, b = VIS_STEP, then an interrupt. Returns 1, or 0 when the ring is full. */
uint32_t os_visit_answer(uint32_t a, uint32_t b)
{
	const uint32_t cur = OFFCHAN_SLOT;
	uint32_t q = R32(cur);
	uint32_t hdr = R32(q + VRG_INDEX);
	uint32_t w = R32(hdr);
	uint32_t r = R32(hdr + 4);
	uint32_t n = w + 1;

	if (n == r || (w == 0x7F && r == 0) || R32(hdr + 4) == n)
		return 0;
	R32(R32(q + VRG_ANSWERS) + 8 * w) = a;
	R32(R32(R32(cur) + VRG_ANSWERS) + 8 * w + 4) = b;
	R32(R32(R32(cur) + VRG_INDEX)) = n == 0x80 ? 0 : n;
	R32(REG_HOST_IRQ) = 0x8000;
	return 1;
}

/* ------------------------------------------------------------------ 0x3F6FC */
static void nibble_set(uint32_t base, uint32_t cnt, uint32_t n)
{
	volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)base;

	while (cnt--) {
		uint32_t x = p[8];
		uint32_t y = p[16];

		x = (x & ~0xF000000u) | (n << 24);
		y = (y & ~0xF000000u) | (n << 24);
		p[8] = x;
		p[16] = y;
		p += 16;
	}
}

/* stock 0x3F6FC: replace bits 24..27 (OR-ed with n << 24, not masked) of the word pairs at
 * +0x20 / +0x40 of every 0x40-byte slot of the three tables 0x489CC (0x230), 0x515CC (0xE2) and
 * 0x54E4C (0x28 slots).  Leaves r0 alone. */
uint32_t os_rate_chains_set(uint32_t n)
{
	nibble_set(0x489CC, 0x230, n);
	nibble_set(0x515CC, 0xE2, n);
	nibble_set(0x54E4C, 0x28, n);
	return n;
}

/* ------------------------------------------------------------------ 0x3FB34, 0x3FC94 */
/* hash of a 3-halfword key {k0 & ~1, k1, k2}: bucket index into the table at *(HASH_BUCKETS) */
static uint32_t key_hash(uint32_t k0, uint32_t k1, uint32_t k2)
{
	uint32_t h = (k0 & ~1u) * 0x257 + k1 * 0x2E3 + k2 * 0x3D7;

	h *= 0x403024;
	return (uint32_t)(((uint64_t)h * 0x3FD) >> 32) & 0xFFFF;
}

/* stock 0x3FB34: what is kept under the address p for the kind a (HNODE_KIND: 1 = a station, 2 = a group), 0 = nothing. The bit 0 of the first byte of the
 * address, the one of the groups, is ignored. */
uint32_t os_hash_find_masked(uint32_t a, const uint16_t *p)
{
	uint32_t k0 = R16((uintptr_t)p) & ~1u;
	uint32_t k1 = R16((uintptr_t)p + 2);
	uint32_t k2 = R16((uintptr_t)p + 4);
	uint32_t e = R32(R32(HASH_BUCKETS) + 4 * key_hash(k0, k1, k2));

	while (e) {
		if (R16(e + HNODE_ADDR_2) == k2 && R16(e + HNODE_ADDR_1) == k1 && R16(e + HNODE_ADDR) == k0 && R8(e + HNODE_KIND) == a)
			return R32(e + HNODE_VALUE);
		e = R32(e + HNODE_NEXT);
	}
	return 0;
}

/* stock 0x3FC94: v is kept under the address p for the kind a. Returns the entry, 0 when all are taken. */
uint32_t os_hash_add(uint32_t a, const uint16_t *p, uint32_t v)
{
	uint32_t e = R32(HASH_FREE);
	uint32_t idx, t;

	if (e == 0)
		return 0;
	R32(HASH_FREE) = R32(e + HNODE_NEXT);
	R16(e + HNODE_ADDR) = R16((uintptr_t)p) & ~1u;
	R16(e + HNODE_ADDR_1) = R16((uintptr_t)p + 2);
	R16(e + HNODE_ADDR_2) = R16((uintptr_t)p + 4);
	R8(e + HNODE_KIND) = (uint8_t)a;
	R32(e + HNODE_VALUE) = v;
	idx = key_hash(R16((uintptr_t)p), R16((uintptr_t)p + 2), R16((uintptr_t)p + 4));
	t = R32(HASH_BUCKETS);
	R32(e + HNODE_NEXT) = R32(t + 4 * idx);
	t = R32(HASH_BUCKETS);
	R32(t + 4 * idx) = e;
	return e;
}

/* ------------------------------------------------------------------ 0x3D7B0 */
/* stock 0x3D7B0: the channel in use in a word: bits 0..7 its number, 8..10 CUR_PRIMARY_POS, 11..13 CUR_WIDTH, 14..15 CUR_BAND, 17 = it is not the one of the
 * interfaces */
uint32_t os_channel_word(void)
{
	uint32_t r;

	r = R8(CUR_CHANNEL) + ((R8(CUR_BAND) & 3u) << 14) + ((R8(CUR_WIDTH) & 7u) << 11) +
	    ((R8(CUR_PRIMARY_POS) & 7u) << 8);
	if (R16(CFG_CHANNEL_WANTED) != R16(CFG_CHANNEL_SET) || R8(CFG_WIDTH_WANTED) != R8(CFG_WIDTH_SET))
		r |= 0x20000;
	return r;
}

/* ------------------------------------------------------------------ 0x8858 */
/* stock 0x8858: nearest-key search in the sorted table of 125 {key, value} word pairs at TAB_NEAREST:
 * binary search, then the entry whose key is closer (ties down) is chosen; returns its value. */
uint32_t os_nearest(uint32_t x)
{
	const uint32_t tab = TAB_NEAREST;
	uint32_t lo = 0, hi = 0x7C, m;

	for (;;) {
		uint32_t k;

		m = (lo + hi) / 2;
		k = R32(tab + 8 * m);
		if (k == x)
			break;
		if (k >= x) {
			if (m == 0)
				break;
			if (R32(tab + 8 * m - 8) >= x) {
				hi = m - 1;
				continue;
			}
			if (x < ((R32(tab + 8 * m - 8) + k) >> 1))
				m--;
			break;
		}
		if (m == 0x7C)
			break;
		if (R32(tab + 8 * m + 8) <= x) {
			lo = m + 1;
			continue;
		}
		if (x > ((R32(tab + 8 * m) + R32(tab + 8 * m + 8)) >> 1))
			m++;
		break;
	}
	return R32(tab + 8 * m + 4);
}

/* ------------------------------------------------------------------ 0x161D8 */
/* stock 0x161D8: sort the n bytes at buf (exchange sort) and return the median
 * (middle byte, or the mean of the two middle ones for even n). */
uint32_t os_median(uint32_t n, uint8_t *buf)
{
	volatile uint8_t *b = buf;
	uint32_t i, j;

	if (n - 1 != 0) {
		for (i = 0; i < n - 1; i++) {
			for (j = i + 1; j < n; j++) {
				uint32_t lo = b[i];
				uint32_t hi = b[j];

				if (hi < lo) {
					b[i] = (uint8_t)hi;
					b[j] = (uint8_t)lo;
				}
			}
		}
	}
	if (n & 1)
		return b[n >> 1];
	return ((uint32_t)b[n >> 1] + b[(n >> 1) - 1]) >> 1;
}

/* ------------------------------------------------------------------ 0x26058 */
/* stock 0x26058: the bytes that a unit can hold to last a microseconds at the rate p (RTE), its preamble included; sel = the streams of a MU unit, 0 = not
 * one. Full symbols only, of 3.6 us with the short guard interval, two by two with STBC, one less with LDPC; at most
 * 65535 in HT, VHT_BYTES_MAX in VHT, 4095 otherwise. */
uint32_t os_scale(const uint32_t *p, uint32_t a, uint32_t sel)
{
	const uintptr_t r = (uintptr_t)p;
	uint32_t base = R8(r + RTE_PREAMBLE);
	uint32_t f = R32(r + RTE_BITS);
	uint32_t flags, t, x, lim, mode;
	uint64_t m;
	uint32_t lo;

	if (base >= 0x60) {
		m = (uint64_t)(a - base) * f;
		x = (uint32_t)(m >> 20) | (uint32_t)((m >> 32) << 12);
		return x >= 0xFFF ? 0xFFF : x;
	}
	if (sel != 0)
		base = R8(VHT_PREAMBLES + sel);
	flags = R32(r + RTE_WORD);
	t = (uint32_t)((int32_t)(a - base) >> 2);
	if (flags & 0x40)
		t = (t * 0x471D) >> 14;
	if (flags & 4)
		t &= ~1u;
	if (flags & 0x400000)
		t -= 1;
	m = (uint64_t)t * f;
	lo = (uint32_t)m;
	{
		uint32_t d = lo - R32(r + RTE_TAIL_BITS);
		uint32_t hi = (uint32_t)(m >> 32) - (lo < R32(r + RTE_TAIL_BITS));

		x = (hi << 12) | (d >> 20);
	}
	lim = R16(r + RTE_CODE);
	mode = lim & 0xC000;
	if (mode == 0x4000)
		lim = 0xFFFF;
	else if (mode == 0x8000)
		lim = R32((sel ? VHT_BYTES_MAX_MU : VHT_BYTES_MAX) + (lim & 0xC));
	else
		lim = 0xFFF;
	return x < lim ? x : lim;
}

/* ------------------------------------------------------------------ 0xD610 */
/* stock 0xD610: switch the block at 0x80002048 / REG_PINS_MODE.. on (on != 0) or off; when on,
 * enable bits 0x2000/0x800 and 0x1000/0x400 of REG_PINS_OUT according to flags 1/2 of the byte 0x50
 * of the record p and its mode word at +0xE8. */
void os_tone_pins(const uint8_t *p, uint32_t on)
{
	if (on) {
		uint32_t v;

		R32(SYS_REGS + 0x48) |= 0x8000;
		R32(REG_PINS_MODE) |= 0x550;
		R32(REG_PINS_IN) &= ~0x3C00u;
		if (R8((uintptr_t)p + 0x50) & 1) {
			uint32_t m = R32((uintptr_t)p + DEV_BAND);

			v = R32(REG_PINS_OUT);
			R32(REG_PINS_OUT) = v | (m == 1 ? 0x2000 : 0x800);
		}
		if (R8((uintptr_t)p + 0x50) & 2) {
			uint32_t m = R32((uintptr_t)p + DEV_BAND);

			v = R32(REG_PINS_OUT);
			R32(REG_PINS_OUT) = v | (m == 1 ? 0x1000 : 0x400);
		}
	} else {
		R32(SYS_REGS + 0x48) &= ~0x8000u;
		R32(REG_PINS_MODE) &= ~0x550u;
		R32(REG_PINS_IN) |= 0x3C00;
		R32(REG_PINS_OUT) &= ~0x3C00u;
	}
}

/* ------------------------------------------------------------------ 0x3C0C4 */
/* stock 0x3C0C4: number of set bits of the status register REG_BSS_MAP (one read). */
uint32_t os_reg_popcount(void)
{
	uint32_t w = R32(REG_BSS_MAP);
	uint32_t n = 0, i;

	for (i = 0; i < 32; i++)
		n += (w >> i) & 1;
	return n;
}

/* ------------------------------------------------------------------ 0x3FBE4 */
/* stock 0x3FBE4: the same, but the address must have its bit 0 as it is in the table, where it is always clear: an address of a group is never found,
 * whatever the kind */
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p)
{
	uint32_t k0 = R16((uintptr_t)p);
	uint32_t k1 = R16((uintptr_t)p + 2);
	uint32_t k2 = R16((uintptr_t)p + 4);
	uint32_t e = R32(R32(HASH_BUCKETS) + 4 * key_hash(k0, k1, k2));

	while (e) {
		if (R16(e + HNODE_ADDR_2) == k2 && R16(e + HNODE_ADDR_1) == k1 && R16(e + HNODE_ADDR) == k0 && R8(e + HNODE_KIND) == a)
			return R32(e + HNODE_VALUE);
		e = R32(e + HNODE_NEXT);
	}
	return 0;
}

/* ------------------------------------------------------------------ 0x339D4 */
/* stock 0x339D4: try to bind the (up to) three peers of the record p (objects at +4, +8, +0xC with
 * their descriptors at +0x10, +0x14, +0x18).  Fails (-1) when p is already bound (byte +1), when a
 * peer is already owned (+0xF8), when the peers disagree on the object word +0x50 or on the
 * descriptor halfword +0x1C (outside bits 0, 1, 4..9), when a width field exceeds 2, when fewer
 * than two peers exist, when the widths add up to more than 3 or the common flags are not 0x8000
 * in 0xFC00.  On success every peer points back to p, p[1] = 1 and 0 is returned. */
uint32_t os_mu_unit_bind(uint32_t grp)
{
	uint32_t common = 0xFFFF, ref = 0, n = 0, sum = 0;
	uint32_t i, o;

	if (R8(grp + MUG_STATE) != 0)
		return 0xFFFFFFFF;
	for (i = 3; i-- > 0;) {
		uint32_t h, t, c;

		o = R32(grp + 4 * i + MUG_STATIONS);
		if (o == 0)
			continue;
		if (R32(o + STN_GROUP) != 0)
			return 0xFFFFFFFF;
		t = R32(o + STN_BSS);
		if (t != ref) {
			if (ref != 0)
				return 0xFFFFFFFF;
			ref = t;
		}
		h = R16(R32(grp + 4 * i + MUG_RATES) + 0x1C);
		t = h & ~0x3F3u;
		if (common != t) {
			if (common != 0xFFFF)
				return 0xFFFFFFFF;
			common = t;
		}
		c = ((h >> 8) & 3) + 1;
		if (c > 2)
			return 0xFFFFFFFF;
		n++;
		sum += c;
	}
	if (n < 2 || sum > 3 || (common & 0xFC00) != 0x8000)
		return 0xFFFFFFFF;
	o = R32(grp + MUG_STATIONS + 8);
	if (o != 0)
		R32(o + STN_GROUP) = grp;
	o = R32(grp + MUG_STATIONS + 4);
	if (o != 0)
		R32(o + STN_GROUP) = grp;
	o = R32(grp + MUG_STATIONS);
	if (o != 0)
		R32(o + STN_GROUP) = grp;
	R8(grp + MUG_STATE) = 1;
	return 0;
}

/* ------------------------------------------------------------------ 0xAD28 */
/* the byte of a register of the block at RADIO_REGS, or 0 when reads are disabled */
static uint32_t blk_rd(uint32_t on, uint32_t a)
{
	return on ? R32(a) & 0xFF : 0;
}

/* stock 0xAD28 (p = DEV_STATE): the second set of registers of the test tone is kept in its block TON, once, then they get other values: 0x22 under 0x37 in the first one,
 * 0xFF, 0xFF, 0x3F, 0x3F, 0x7F, 0x7E, and bits 6 and 7 cleared in the last one. Returns the block. */
uint32_t os_tone_save(uint32_t p)
{
	uint32_t r = p + DEV_TONE;
	uint32_t rd, wr, v;

	if (R32(r + TON_SAVED_2) != 0)
		return r;
	rd = R32(IO_READ_ON);
	R8(r + TON_20) = blk_rd(rd, RADIO_REGS + 0x20) & 0x37;
	R8(r + TON_1AC) = blk_rd(rd, RADIO_REGS + 0x1AC);
	R8(r + TON_1B0) = blk_rd(rd, RADIO_REGS + 0x1B0);
	R8(r + TON_560) = blk_rd(rd, RADIO_REGS + 0x560);
	R8(r + TON_564) = blk_rd(rd, RADIO_REGS + 0x564);
	R8(r + TON_1E8) = blk_rd(rd, RADIO_REGS + 0x1E8);
	R8(r + TON_1EC) = blk_rd(rd, RADIO_REGS + 0x1EC);
	R8(r + TON_C98) = blk_rd(rd, RADIO_REGS + 0xC98);
	v = blk_rd(rd, RADIO_REGS + 0x20) & ~0x37u;
	wr = R32(IO_WRITE_ON);
	if (wr) {
		R32(RADIO_REGS + 0x20) = v | 0x22;
		R32(RADIO_REGS + 0x1AC) = 0xFF;
		R32(RADIO_REGS + 0x1B0) = 0xFF;
		R32(RADIO_REGS + 0x560) = 0x3F;
		R32(RADIO_REGS + 0x564) = 0x3F;
		R32(RADIO_REGS + 0x1E8) = 0x7F;
		R32(RADIO_REGS + 0x1EC) = 0x7E;
	}
	v = blk_rd(rd, RADIO_REGS + 0xC98) & ~0xC0u;
	if (wr)
		R32(RADIO_REGS + 0xC98) = v;
	R32(r + TON_SAVED_2) = 1;
	return r;
}

/* ------------------------------------------------------------------ 0x36C8, 0x3738 */
/* stock 0x36C8: the same for a VHT rate: its number b (MCS + 10 for each stream more + 30 for each width more), c = short guard interval, d = streams less
 * one */
uint32_t os_vht_time(uint32_t a, uint32_t b, uint32_t c, int32_t d)
{
	uint32_t h = R16(BITS_VHT + 2 * b);
	uint32_t q = ROM_UDIV(h + 8 * a + 0x15, h);

	if (c != 0)
		q -= q / 10;
	return (q << 2) + (d >= 2 ? 8 : 0) + (d >= 1 ? 4 : 0) + 0x28 + R8(CFG_SIGNAL_US);
}

/* stock 0x3738: the same for an HT rate: its MCS, + 0x80 at 40 MHz, c = short guard interval */
uint32_t os_ht_time(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t f = b & 0x1F;
	uint32_t h = R16(BITS_HT + 2 * (f | ((b >> 2) & 0x20)));
	uint32_t q = ROM_UDIV(h + 8 * a + 0x15, h);

	if (c != 0)
		q -= q / 10;
	return (q << 2) + (f >= 0x10 ? 8 : 0) + (f >= 8 ? 4 : 0) + 0x24 + R8(CFG_SIGNAL_US);
}

/* ------------------------------------------------------------------ 0x20DC4 */
/* stock 0x20DC4: accept (return a mask) or reject (0xFFFF) the pair (a, b) for the mode word at
 * RADAR_REGION (1, 2 or 3; mode 3 looks at d[0x138]) and the flag c: the mean (a + b) / 2
 * (at least 1) is compared against a window; when c is set the upper bound is derived with the ROM
 * division and the window [r6 + 4], else the lower bound is a constant. */
uint32_t os_radar_width_check(uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
	uint32_t m = (a + b) >> 1;
	uint32_t mul = 0xFF, div = 2, hi = 0, lim = 0xFF, add = 0, res = 0xFFFF;
	int div_path;

	if (m == 0)
		m = 1;
	if ((int32_t)(a - b) > 2)
		return 0xFFFF;
	switch (R32(RADAR_REGION)) {
	case 1:
		if (c) {
			mul = 0x32 * 4;
			div = 5;
			hi = 0x64;
			res = 0x105;
			div_path = 1;
		} else {
			lim = 1;
			add = 0x14;
			res = 0xFF00;
			div_path = 0;
		}
		break;
	case 2:
		if (c) {
			mul = 0x14;
			hi = 0x1E;
			res = 0x205;
			div_path = 1;
		} else {
			lim = 1;
			add = 0x1E;
			res = 0xFF00;
			div_path = 0;
		}
		break;
	case 3: {
		uint32_t t = R32(d + DEV_CHANNEL_SET);

		if (t - 0x34 <= 0xC) {
			if (c)
				return 0xFFFF;
			lim = 1;
			add = 1;
			res = 0xFF00;
			div_path = 0;
		} else if (t - 0x64 <= 0x28) {
			if (c) {
				mul = 0x32 * 4;
				div = 5;
				hi = 0x64;
				res = 0x317;
				div_path = 1;
			} else {
				lim = 1;
				add = 0x14;
				res = 0xFF00;
				div_path = 0;
			}
		} else {
			div_path = c != 0;
		}
		break;
	}
	default:
		div_path = c != 0;
		break;
	}
	if (div_path) {
		uint32_t q = ROM_UDIV(mul, div) - 4;

		if ((int32_t)q > (int32_t)m || m > hi + 4)
			return 0xFFFF;
		return res;
	}
	if (m < lim || add + 4 < m)
		return 0xFFFF;
	return res;
}

/* ------------------------------------------------------------------ D48 image */
/* stock 0xD4806748: write the six bytes of p to the registers REG_OWN_ADDR (bytes 0..3, little endian)
 * and REG_OWN_ADDR_2 (bytes 4, 5); returns p[5]. */
uint32_t os_own_addr_set_2(const uint8_t *p)
{
	uint32_t lo = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
	uint32_t hi = p[4] | p[5] << 8;

	R32(REG_OWN_ADDR) = lo;
	R32(REG_OWN_ADDR_2) = hi;
	return p[5];
}

/* stock 0xD4802FB4 (D48 image): the word at NODE_SCHED + 0x10 divided by 1000 (multiplication by 0x10624DD3,
 * high word, shift by 6). */
uint32_t os_div1000(void)
{
	return (uint32_t)(((uint64_t)R32(NODE_SCHED + 0x10) * 0x10624DD3u) >> 32) >> 6;
}

/* stock 0xD4805678 (D48 image): set bit 1 of the register SYS_REGS + 0xBC, bit 31 of +0 and bits 18 and 21
 * of +0x48.  Returns the register base (r0 is never changed). */
uint32_t os_regs_set(void)
{
	const uint32_t g = SYS_REGS;

	R32(g + 0xBC) = R32(g + 0xBC) | 2;
	R32(g) = R32(g) | 0x80000000u;
	R32(g + 0x48) = R32(g + 0x48) | 0x240000;
	return g;
}

/* stock 0xD4809A28: the report is to be sent again. Returns 1. */
uint32_t os_mu_report_again(void)
{
	R8(MU_REPORT_NEW) = 1;
	return 1;
}

/* stock 0xD480A4D0 (D48 image): clear the three words of the list header p; returns p. */
uint32_t os_list_init(uint32_t *p)
{
	p[0] = 0;
	p[1] = 0;
	p[2] = 0;
	return (uint32_t)(uintptr_t)p;
}

/* stock 0xD480B40C (D48 image): zero the six bytes at p: with p even three halfwords (+4, +0, +2), with p odd the
 * bytes +5 and +0 and the halfwords at +1 and +3.  Returns p, or p + 1 when p is odd. */
uint32_t os_clear6(uint8_t *p)
{
	if (((uintptr_t)p & 1) == 0) {
		*(volatile uint16_t *)(p + 4) = 0;
	} else {
		p[5] = 0;
		*p = 0;
		p++;
	}
	*(volatile uint16_t *)p = 0;
	*(volatile uint16_t *)(p + 2) = 0;
	return (uint32_t)(uintptr_t)p;
}

/* stock 0xD480A3DC (D48 image): append the node n to the list l = {head, tail, count}: the empty list takes
 * n as head, otherwise the node at the tail gets n in its first word; the tail becomes n, n's first word
 * gets the head and the count is incremented.  Returns l. */
uint32_t os_list_add(uint32_t *l, uint32_t *n)
{
	if (l[0] == 0)
		l[0] = (uint32_t)(uintptr_t)n;
	else
		*(volatile uint32_t *)(uintptr_t)l[1] = (uint32_t)(uintptr_t)n;
	l[1] = (uint32_t)(uintptr_t)n;
	n[0] = l[0];
	l[2] = l[2] + 1;
	return (uint32_t)(uintptr_t)l;
}

/* stock 0xD48006E8 (D48 image): store the code b at CAL_RATE_CODE and a rate base chosen from (a, b)
 * (0x96E for b = 14, 0x967 for b < 14 with a = 0, 0x1388 below 0xB6, else one of four bases by ranges
 * of b - 0xC9 / 0xD3 / 0xDC) plus 5 * b at +0x10 (word) and +4 (halfword).  Returns the sum. */
uint32_t os_rate_base(uint32_t a, uint32_t b)
{
	const uint32_t g = CHAN_BYTES;
	uint32_t r;

	R32(CAL_RATE_CODE) = b;
	if (b == 0xE)
		r = 0x96E;
	else if (b < 0xE && a == 0)
		r = 0x967;
	else if (b < 0xB6)
		r = 0x1388;
	else if (b - 0xC9 <= 9)
		r = 0xF61;
	else if (b - 0xD3 <= 8)
		r = 0xF32;
	else if (b - 0xDC <= 6)
		r = 0xF0A;
	else
		r = 0xFA0;
	r += 5 * b;
	R32(CAL_LIMIT) = r;
	R16(g + 4) = (uint16_t)r;
	return r;
}

/* stock 0x62BC: clear bits 23..25 (0x3800000) of the fourteen registers 0x8000A100 + 4 * k, k = 0..13, one read-modify-write after
 * the other.  Returns the value written last. */
uint32_t os_regs_clr(void)
{
	uint32_t k, v = 0;

	for (k = 0; k < 14; k++) {
		v = R32(REG_RATE(k)) & ~0x3800000u;
		R32(REG_RATE(k)) = v;
	}
	return v;
}

/* stock 0x13B8 / 0x13E0 / 0x1408: write an event bit (0x80000 / 0x100000 / 0x8000) to the
 * REG_HOST_IRQ register, then, when the descriptor at TASK_NOTIFY is armed, store descriptor word
 * 0x1C through the pointer in descriptor word 0x18. */
#define HW_ACK(bit) do {						\
		R32(REG_HOST_IRQ) = (bit);				\
		if (R32(TASK_NOTIFY) != 0)				\
			R32(R32(NOTIFY_AT)) = R32(NOTIFY_VALUE);	\
	} while (0)

void os_host_irq_radar(void)
{
	HW_ACK(0x80000);
}

void os_host_irq_channel(void)
{
	HW_ACK(0x100000);
}

void os_host_irq_15(void)
{
	HW_ACK(0x8000);
}

/* ------------------------------------------------------------------ 0x3B8DC, 0x3B90C */
/* stock 0x3B8DC: the element 0x46: the radio measurements that the interfaces can make */
void os_measure_element_init(void)
{
	R8(BCN_MEASURES + IE_ID) = 0x46;
	R8(BCN_MEASURES + IE_BYTES) = 5;
	R8(BCN_MEASURES + IE_BODY) = R8(BCN_MEASURES + IE_BODY) | 0x73;
	R8(BCN_MEASURES + IE_BODY + 2) = R8(BCN_MEASURES + IE_BODY + 2) | 1;
}

/* stock 0x3B90C: the element BSS load, before the first count of the load */
void os_load_element_init(void)
{
	uint32_t v;

	R8(BCN_BSS_LOAD + IE_ID) = 0xB;
	R8(BCN_BSS_LOAD + IE_BYTES) = 5;
	R16(BCN_BSS_LOAD + IE_STATIONS) = R16(STA_COUNT);
	R8(BCN_BSS_LOAD + IE_LOAD) = 1;
	v = R16(BCN_ADMISSION);
	R8(BCN_BSS_LOAD + IE_ADMISSION) = (uint8_t)v;
	R8(BCN_BSS_LOAD + IE_ADMISSION_1) = (uint8_t)(v >> 8);
}

/* stock 0x7C14: write v to bank register n of RADIO_REGS when the write flag at IO_WRITE_ON is set. */
void os_bank_write(uint32_t n, uint32_t v)
{
	if (R32(IO_WRITE_ON) != 0)
		R32(RADIO_REGS + 4 * n) = v;
}

/* stock 0x3CED0: ASSOC_ONE_STREAM of the station n */
void os_sta_one_stream_set(uint32_t n, uint32_t v)
{
	R8(STA(n) + ASSOC_ONE_STREAM) = (uint8_t)v;
}

/* ------------------------------------------------------------------ 0x1F7F4 */
/* stock 0x1F7F4: the speed of the rate word *p, in kbit/s (RATE_KBPS_) */
uint32_t os_rate_speed(const uint32_t *p)
{
	uint32_t w = *p;
	uint32_t i = (w >> 8) & 0x7F;
	uint32_t t = w & 3;

	if (t == 1)
		return R32(RATE_KBPS_HT + 16 * i + 8 * ((w >> 4) & 3) + 4 * ((w >> 6) & 1));
	if (t == 2) {
		uint32_t k = 3 * ((w >> 4) & 3) + ((i >> 4) & 3);

		k = (((w >> 8) & 0xF) + 5 * k * 2) * 2 + ((w >> 6) & 1);
		return R32(RATE_KBPS_VHT + 4 * k);
	}
	return R32(RATE_KBPS_LEGACY + 4 * i);
}

/* ------------------------------------------------------------------ 0x3FF94 */
/* stock 0x3FF94: number of set bits of x. */
uint32_t os_popcount(uint32_t x)
{
	uint32_t n = 0;

	while (x) {
		x &= x - 1;
		n++;
	}
	return n;
}

/* ------------------------------------------------------------------ 0xF614 */
/* stock 0xF614: clear the word at CODES_GIVEN and fill the 32 halfwords from CODE_TABLE_ASKED with 0x1E. */
void os_code_table_clear(void)
{
	uint32_t i;

	R32(CODES_GIVEN) = 0;
	for (i = 0; i < 16; i++) {
		R16(CODE_TABLE_ASKED + 4 * i) = 0x1E;
		R16(0x467B6 + 4 * i) = 0x1E;
	}
}

/* ------------------------------------------------------------------ 0x3C9EC */
/* stock 0x3C9EC: the width at which the station n is sent to, as CUR_WIDTH: the one of the channel, but not wider than what it receives; at 80 MHz or more,
 * one that has HT only gets 40 MHz */
uint32_t os_sta_width(uint32_t n)
{
	uint32_t c = R32(CUR_WIDTH);
	uint32_t w = R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) | R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS_1) << 8 | R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS_2) << 16 |
		     (uint32_t)R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS_3) << 24;

	if (w == 0) {
		if (c < 4 && c != 1)
			return 0;
		return (R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) & 2) ? 1 : 0;
	}
	switch (R8(STA(n) + ASSOC_PEER + PEER_WIDTH)) {
	case 0:
		return 0;
	case 1:
		return c != 0 ? 1 : 0;
	case 2:
		return c < 4 ? (c & 0xFF) : 4;
	case 3:
		return c >= 5 ? 5 : (c & 0xFF);
	default:
		return 4;
	}
}

/* ------------------------------------------------------------------ D48 image */
/* stock 0xD4807694: update the register REG_IRQ_MASK_A: r |= m when on != 0, else r &= ~m;
 * returns the value written. */
uint32_t os_irq_mask_a_set(uint32_t m, uint32_t on)
{
	uint32_t r = R32(REG_IRQ_MASK_A);

	r = on != 0 ? (m | r) : (r & ~m);
	R32(REG_IRQ_MASK_A) = r;
	return r;
}

/* ------------------------------------------------------------------ 0x25F0, 0x21F0 */
/* stock 0x25F0: forward byte copy of n bytes (the stock unrolls it by two; r0 is left pointing
 * into the destination and is not a result). */
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n)
{
	volatile uint8_t *dv = d;
	volatile const uint8_t *sv = s;

	while (n--)
		*dv++ = *sv++;
}

/* stock 0x21F0: fill n bytes with the low byte of v. */
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n)
{
	volatile uint8_t *dv = d;

	while (n--)
		*dv++ = (uint8_t)v;
}

/* ------------------------------------------------------------------ 0x2A7A0, 0x2A8B0 */
/* stock 0x2A7A0: load six words of the record p into the register image at HOST_TX_RING..0x190
 * (with the constants 0x400 / 0x4000 next to them) and raise the flag word at HOST_RINGS_ON.
 * Returns 1. */
uint32_t os_host_rings_set(const uint32_t *p)
{
	R32(TX_SHARED_MAX) = 0x40000;
	R32(HOST_TX_SIZE) = 0x400;
	R32(HOST_TX_RING) = p[0];
	R32(HOST_TXDONE_SIZE) = 0x400;
	R32(HOST_TXDONE_RING) = p[1];
	R32(HOST_RX_SIZE) = 0x4000;
	R32(HOST_RX_RING) = p[2];
	R32(HOST_RXDONE_SIZE) = 0x4000;
	R32(HOST_RXDONE_RING) = p[3];
	R32(HOST_ACNT_RING) = p[5];
	R32(HOST_ACNT_SIZE) = p[4];
	R32(HOST_RINGS_ON) = 1;
	return 1;
}

/* stock 0x2A8B0: unless the halfword at CHIP_REVISION is >= 3, clear flag byte 2 (x != 0) or 1
 * (x == 0) of the pair at TX_PAIR; when both flags are then clear, clear the low 10 bits of
 * reg REG_REQUEST and copy two words of TX_PAIR to the registers 0x8000A478 / 0x8000A47C.
 * Returns x (unchanged) when the halfword is >= 3, the flag byte sum when non-zero, else
 * 0x8000A47C. */
uint32_t os_ctl(uint32_t x)
{
	uint32_t f;

	if (R16(CHIP_REVISION) >= 3)
		return x;
	if (x != 0)
		R8(REQUEST_1) = 0;
	else
		R8(REQUEST_0) = 0;
	f = R8(REQUEST_0) | R8(REQUEST_1);
	if (f != 0)
		return f;
	R32(REG_REQUEST) = R32(REG_REQUEST) & ~0x3FFu;
	R32(MAC_REGS + 0x478) = R32(REQUEST_KEPT);
	R32(MAC_REGS + 0x47C) = R32(REQUEST_KEPT_2);
	return MAC_REGS + 0x47C;
}

/* ------------------------------------------------------------------ D48 image */
/* stock 0xD4809D1C: the address x of the report and the limits of the groups, at the start. Returns x. */
uint32_t os_mu_report_start(uint32_t x)
{
	R32(LINK_REPORT) = x;
	R32(LINK_LEAK_MAX) = 0x1333;
	R32(LINK_LEAK_8) = 0x28F;
	return x;
}

/* stock 0xD4805630: SPEC_RUNNING = x, with TICKS as its start (1) or its end. Returns that time. */
uint32_t os_spectral_run_set(uint32_t x)
{
	uint32_t v;

	R32(SPEC_RUNNING) = x;
	v = R32(TICKS);
	if (x != 1) {
		R32(SPEC_BEGAN) = 0;
		R32(SPEC_ENDED) = v;
		return v;
	}
	R32(SPEC_BEGAN) = v;
	R32(SPEC_GATE_RADIO) = 0;
	if (v != 0)
		return v;
	R32(SPEC_BEGAN) = 0xFFFFFFFF;
	return 0xFFFFFFFF;
}

/* ------------------------------------------------------------------ 0x2032C */
/* stock 0x2032C: is a pulse of the width b, a after the one before, one of a radar? For each of the c kinds of the list d (RDT) whose interval holds a, or a / 2, within
 * RADAR_UNIT, and whose width holds b, within 1: the interval, in RADAR_UNIT, goes to the first free one of its 10 words of RADAR_LISTS (the place is not looked for from
 * 0 again for the next kinds), and the byte e of the kind is counted up. Returns 0 when there was one, else 0xFFFF. */
uint32_t os_radar_match(uint32_t a, uint32_t b, uint32_t c, const uint8_t *d, uint8_t *e)
{
	uint32_t g = R8(RADAR_UNIT);
	uint32_t found = 0, slot = 0, i;

	if (c == 0)
		return 0xFFFF;
	for (i = 0; (i & 0xFFFF) < c; i = (i + 1) & 0xFFFF) {
		uint32_t en = (uintptr_t)d + RDT_SIZE * i;
		uint32_t lo = R16(en + RDT_INTERVAL_MIN) - g;
		uint32_t hi = R16(en + RDT_INTERVAL_MAX) + g;

		if (!((lo <= a && a <= hi) || (lo <= a / 2 && a / 2 <= hi)))
			continue;
		if (b < R8(en + RDT_WIDTH_MIN) - 1u || R8(en + RDT_WIDTH_MAX) + 1u < b)
			continue;
		{
			uint32_t w = RADAR_LISTS + 40 * i;

			while (R32(w + 4 * slot) != 0 && slot < 10)
				slot = (slot + 1) & 0xFFFF;
			if (R32(w + 4 * slot) == 0 && slot < 10)
				R32(w + 4 * slot) = ROM_UDIV(a, g);
		}
		found = 1;
		R8((uintptr_t)e + i) = R8((uintptr_t)e + i) + 1;
	}
	return found == 1 ? 0 : 0xFFFF;
}

uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);

#define BLK16	0x6D10Cu	/* 16 byte block */
#define BLK16_SET	(CRYSTAL_SLOTS + 0x18)	/* 1 once BLK16 has been written */


/* 0x106C4: copies the 32 byte block to d, which the stock clears first; returns what the copy returns */
uint32_t os_blk32_get(uint32_t d)
{
	os_memset_lib(PTR(d), 0x20, 0);
	return os_memmove_lib(PTR(d), PTR(CAL_HEADER), 0x20);
}

/* 0x10C84: marks the 16 byte block as set, then copies it from s; returns 1 */
uint32_t os_blk16_set(uint32_t s)
{
	R32(BLK16_SET) = 1;
	os_memmove_lib(PTR(BLK16), PTR(s), 0x10);
	return 1;
}

/* 0x10CAC: copies the 16 byte block to d if it has been set; returns 1, or 0 if it was never set (d untouched) */
uint32_t os_blk16_get(uint32_t d)
{
	if (R32(BLK16_SET) == 0)
		return 0;
	os_memmove_lib(PTR(d), PTR(BLK16), 0x10);
	return 1;
}

/* ------------------------------------------------------------------ 0x28EA0 */
/* stock 0x28EA0 (tail call): the block record of the table UNIT_BLOCKS at 1120 * ((halfword +0x18 of p) * 8 + 0x80 + a)
 * is passed with b to the stock service 0x2B3E4.  Returns its result. */
uint32_t os_blk_call(const uint8_t *p, uint32_t a, uint32_t b)
{
	uint32_t k = 8 * R16((uintptr_t)p + 0x18) + 0x80 + a;

	return os_node_flush((uint8_t *)(uintptr_t)(R32(UNIT_BLOCKS) + 1120 * k), b);
}

/* stock 0x3EC44: an accounting record of two words for the host: its code a and its detail b. Returns a. */
uint32_t os_acnt_note(uint32_t a, uint32_t b)
{
	uint32_t o = cpsr_read(), p;

	cpsr_write_c(o | 0xC0);
	p = blk_get(2);
	cpsr_write_c(o);
	R8(p + ACN_DETAIL) = (uint8_t)b;
	R16(p + ACN_CODE) = a;
	return a;
}

/* stock 0x3ED1C: an accounting record of three words for the host: its code a and its value b. Returns a. */
uint32_t os_acnt_note_word(uint32_t a, uint32_t b)
{
	uint32_t o = cpsr_read(), p;

	cpsr_write_c(o | 0xC0);
	p = blk_get(3);
	cpsr_write_c(o);
	R32(p + ACN_VALUE) = b;
	R16(p + ACN_CODE) = a;
	R8(p + ACN_DETAIL) = 0;
	return a;
}

/* ---- 0xD750 (the halfword +8 of a frame compared to 0x28) and 0x35228 (the word +8 of an object kept at HOST_ACNT_RING) */

/* stock 0xD750: 1 when the halfword +8 of p is 0x28, else 0. */
uint32_t os_cmd_is_28(uint32_t p)
{
	return R16(p + 8) == 0x28;
}

/* stock 0x35228: the word +8 of p to HOST_ACNT_RING; returns 1. */
uint32_t os_host_acnt_ring_set(uint32_t p)
{
	R32(HOST_ACNT_RING) = R32(p + 8);
	return 1;
}

/* stock 0xD48062E4 (D48 image): write a to REG_PAIRS_INDEX, then store the registers REG_PAIRS_LOW and REG_PAIRS_HIGH in
 * *b and *c; returns 1. */
uint32_t os_pair_reg_read(uint32_t a, uint32_t *b, uint32_t *c)
{
	R32(REG_PAIRS_INDEX) = a;
	*b = R32(REG_PAIRS_LOW);
	*c = R32(REG_PAIRS_HIGH);
	return 1;
}
