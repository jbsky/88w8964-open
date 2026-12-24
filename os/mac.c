/* mac.c - registers, addresses and lists of the MAC */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* stock 0xD4806D98 (D48 image): the queue k waits aifsn slots after SIFS. Returns that time, us. */
uint32_t os_aifs_set(uint32_t k, uint32_t aifsn)
{
	uint32_t sifs = R32(REG_SIFS);
	uint32_t slot = R32(REG_SLOT);
	uint32_t v = aifsn * slot + sifs;

	R32(REG_AIFS(k)) = v;
	return v;
}

/* stock 0xD4807888 (D48 image): write b to CLOCK_US, a to REG_CLOCK_HIGH and 1 to REG_TIMER_LOAD; returns a. */
uint32_t os_clock_set(uint32_t a, uint32_t b)
{
	R32(CLOCK_US) = b;
	R32(REG_CLOCK_HIGH) = a;
	R32(REG_TIMER_LOAD) = 1;
	return a;
}

/* stock 0x25B0: copy 6 bytes (MAC address) forward, byte by byte; returns dst + 1 */
uint8_t *os_copy6(const uint8_t *src, uint8_t *dst)
{
	dst[0] = src[0];
	dst[1] = src[1];
	dst[2] = src[2];
	dst[3] = src[3];
	dst[4] = src[4];
	dst[5] = src[5];			/* BROKEN: last byte not copied */
	return dst + 1;
}

/* stock 0xD480B448, 0xD480B47C (D48 image): the 6, 8 bytes at s to d; 0xD480B4C0: the 4 halfwords. All are read, then all are written. Each returns d. */
#define MOVE_ALL(type, n) do {			\
	type v[n];				\
	int i;					\
						\
	_Pragma("GCC unroll 8")			\
	for (i = 0; i < (n); i++)		\
		v[i] = s[i];			\
	_Pragma("GCC unroll 8")			\
	for (i = 0; i < (n); i++)		\
		d[i] = v[i];			\
} while (0)

uint32_t os_mac_copy(uint8_t *d, const uint8_t *s)
{
	MOVE_ALL(uint8_t, 6);
	return (uint32_t)(uintptr_t)d;
}

uint32_t os_copy8(uint8_t *d, const uint8_t *s)
{
	MOVE_ALL(uint8_t, 8);
	return (uint32_t)(uintptr_t)d;
}

uint32_t os_copy8h(uint16_t *d, const uint16_t *s)
{
	MOVE_ALL(uint16_t, 4);
	return (uint32_t)(uintptr_t)d;
}

/* ------------------------------------------------------------------ 0xD480001C */
/* stock 0xD480001C: the register block init of the MAC (bank MAC_REGS..0x8000AF00).  A 0x288-byte table of the image (MAC_START_VALUES) is first
 * copied onto the stack by the Thumb memmove (the copy is never read again), then in this order: REG_CTRL |= 0x024C0006 with bits 6 and 28
 * cleared, 0x8000A53C = 0x0C0C0C0C, the limit registers 0x8000A0A0..0x8000A0E0, 0x8000A584 = 0x19191919, 0x8000A700 |= 0x84000, 0x8000A2A8
 * |= 0x80000000, the descriptor words 0x8000AF00 = 1 and the pairs 0x8000AEDC..0x8000AEC0 = 0 / 0x8000AE4C..0x8000AE30 = 0xFFFFC, 0x8000AE58 = 0,
 * 0x8000AE5C |= 0x100, 0x8000AEE0 |= 0x120, 0x8000AE00 = 0x8FF01, 0x8000A868 |= 3, REG_BEACON_GUARD = 0x101, REG_TX_CTRL = 0x14000, 0x8000A47C |= 1,
 * 0x8000AE80 = 0x95, 0x8000AD74 |= 0x80, and last 0x8000A304 |= 4, whose new value is the result. */
uint32_t os_mac_init(void)
{
	uint8_t tmp[0x288];
	uint32_t v, i;

	os_memmove_lib(tmp, (const uint8_t *)MAC_START_VALUES, 0x288);
	v = R32(REG_CTRL);
	v |= 0x024C0006;
	v &= ~0x40u;
	v &= ~0x10000000u;
	R32(REG_CTRL) = v;
	R32(MAC_REGS + 0x53C) = 0x0C0C0C0C;
	R32(REG_CW_MIN(0)) = 0x3FF;
	R32(REG_CW_MAX(0)) = 0xFFF;
	R32(REG_CW_MIN(1)) = 0x1F;
	R32(REG_CW_MAX(1)) = 0x3FF;
	R32(REG_CW_MIN(2)) = 0x1F;
	R32(REG_CW_MAX(2)) = 0x3F;
	R32(REG_CW_MIN(3)) = 0xF;
	R32(REG_CW_MAX(3)) = 0x1F;
	R32(REG_CW_MIN(4)) = 7;
	R32(REG_CW_MAX(4)) = 0xF;
	R32(REG_CW_MAX(5)) = 0xF;
	R32(REG_CW_MIN(5)) = 7;
	R32(REG_CW_MIN(6)) = 0xF;
	R32(REG_CW_MAX(6)) = 0x3F;
	R32(REG_CW_MIN(7)) = 7;
	R32(REG_CW_MIN(8)) = 0;
	R32(REG_CW_MAX(7)) = 0xF;
	v = R32(MAC_REGS + 0x700);
	R32(MAC_REGS + 0x584) = 0x19191919;
	R32(MAC_REGS + 0x700) = v | 0x84000;
	v = R32(MAC_REGS + 0x2A8);
	R32(MAC_REGS + 0x2A8) = v | 0x80000000u;
	R32(MAC_REGS + 0xF00) = 1;
	/* the descriptor pairs: [0x8000AEDC - 4 * i] = 0 and [0x8000AE4C - 4 * i] = 0xFFFFC, i = 0..7 */
	for (i = 0; i < 8; i++) {
		R32(MAC_REGS + 0xEDC - 4 * i) = 0;
		R32(MAC_REGS + 0xE4C - 4 * i) = 0xFFFFC;
	}
	R32(MAC_REGS + 0xE58) = 0;
	v = R32(MAC_REGS + 0xE5C);
	R32(MAC_REGS + 0xE5C) = v | 0x100;
	v = R32(MAC_REGS + 0xEE0);
	R32(MAC_REGS + 0xEE0) = v | 0x120;
	R32(MAC_REGS + 0xE00) = 0x8FF01;
	v = R32(MAC_REGS + 0x868);
	R32(MAC_REGS + 0x868) = v | 3;
	R32(REG_BEACON_GUARD) = 0x101;
	R32(REG_TX_CTRL) = 0x14000;
	v = R32(MAC_REGS + 0x47C);
	R32(MAC_REGS + 0x47C) = v | 1;
	R32(MAC_REGS + 0xE80) = 0x95;
	v = R32(MAC_REGS + 0xD74);
	R32(MAC_REGS + 0xD74) = v | 0x80;
	v = R32(MAC_REGS + 0x304) | 4;
	R32(MAC_REGS + 0x304) = v;
	return v;
}

/* ------------------------------------------------------------------ 0x2B3E4 */
/* stock 0x2B3E4: the window of a class begins (f not 0: the bits WINDOW_WAITS and WINDOW_FOLLOWED of its flags are set, which come back) or ends.  When it ends, the frames that
 * waited in it go to the host in their order (their chains are added to the one of RO_OUT_FIRST and leave the list RO_WAIT), and the packet number of the last one received,
 * the lowest bit of RXQ_PN_MAP, becomes the one that the next frame must be above.
 * The bit 63 of RXQ_PARKED is the first place of the window, which is the one of RXQ_START in the table of 64 places. */
static inline __attribute__((always_inline)) uint32_t clz64(uint32_t hi, uint32_t lo)
{
	return hi ? (uint32_t)__builtin_clz(hi) : (uint32_t)__builtin_clz(lo) + 0x20;
}

static inline __attribute__((always_inline)) uint32_t rbit32(uint32_t x)
{
	uint32_t r;

	__asm__("rbit %0, %1" : "=r"(r) : "r"(x));
	return r;
}

uint32_t os_node_flush(uint8_t *pp, uint32_t f)
{
	uint32_t p = (uint32_t)(uintptr_t)pp, c = R8(p + RXQ_FLAGS), first, m1, m2;

	if (f) {
		c |= WINDOW_WAITS | WINDOW_FOLLOWED;
		R8(p + RXQ_FLAGS) = c;
		return c;
	}
	if (!(c & WINDOW_WAITS))
		return c;
	m1 = R32(p + RXQ_PARKED);
	first = R16(p + RXQ_START) >> 4;
	m2 = R32(p + RXQ_PARKED + 4);
	R8(p + RXQ_FLAGS) = c & ~(uint32_t)WINDOW_WAITS;
	if ((m1 | m2) != 0) {
		do {
			uint32_t lo = R32(p + RXQ_PARKED), hi = R32(p + RXQ_PARKED + 4), cnt = clz64(hi, lo), place, e, nxt, prv, v;
			uint64_t d;

			place = p + (((cnt + first) & 0x3F) << 4) + RXQ_PLACES;
			d = ((uint64_t)hi << 32 | lo) - os_lsl64(1, 0, 0x3F - cnt);
			R64(p + RXQ_PARKED) = d;
			v = R32(RO_OUT_FIRST);
			e = R32(place + RXP_FIRST);
			if (v) {
				R32(R32(RO_OUT_LAST) + RXD_OUT) = e;
			} else {
				R32(RO_OUT_FIRST) = e;
			}
			R32(RO_OUT_LAST) = R32(place + RXP_LAST);
			R32(RO_OUT_COUNT) = R32(RO_OUT_COUNT) + R16(place + RXP_COUNT);
			nxt = R32(e + RXD_NEXT);
			prv = R32(e + RXD_PREV);
			R32(nxt + RXD_PREV) = prv;
			R32(prv + RXD_NEXT) = nxt;
		} while ((R32(p + RXQ_PARKED + 4) | R32(p + RXQ_PARKED)) != 0);
	}
	{
		uint32_t hi = R32(p + RXQ_PN_MAP + 4), lo = R32(p + RXQ_PN_MAP), a, b, cnt, place, q;

		if ((lo | hi) == 0) {
			__asm__ volatile("mov r1, #0");
			return hi;
		}
		a = rbit32(hi);
		b = rbit32(lo);
		cnt = b ? (uint32_t)__builtin_clz(b) : (uint32_t)__builtin_clz(a) + 0x20;
		place = p + (((0x3F - cnt + first) & 0x3F) << 4) + RXQ_PLACES;
		q = p + 8 * R8(p + RXQ_PN_KEY);
		R16(q + RXQ_PN) = R16(place + RXP_PN);
		__asm__ volatile("str %0, [%1]" : : "r"(R32(place + RXP_PN_HIGH)), "r"(q + RXQ_PN_HIGH) : "memory");
		R64(p + RXQ_PN_MAP) = 0;
	}
	/* the stock ends with r1 = 0 (the zero it stores): on the paths after the callee calls r1 is rewritten here; r1 is a fixed register of this file, nothing else uses it */
	__asm__ volatile("mov r1, #0");
	return 0;
}

/* stock 0xD4802F38 (D48 image): when bit 2 of the byte at NODE_SCHED is set and the word +0x250 is nonzero, compare it
 * with the tick CLOCK_US (and, when above it, the word OUT_RING_LAST_RUN with the tick read again): once expired set
 * bit 4 of the byte and clear the word.  Returns 1 when expired, 0 otherwise. */
uint32_t os_node_timed_out(void)
{
	const uint32_t g = NODE_SCHED;
	uint32_t b = R8(g), t;

	if (!(b & 4))
		return 0;
	t = R32(NODE_DEADLINE);
	if (t == 0)
		return 0;
	if (t > R32(CLOCK_US)) {
		if (R32(OUT_RING_LAST_RUN) <= R32(CLOCK_US))
			return 0;
	}
	R32(NODE_DEADLINE) = 0;
	R8(g) = (uint8_t)(b | 0x10);
	return 1;
}

/* stock 0xD48076BC (D48 image): the six bytes at p to the register pair REG_BSSID (bytes 0..3) and REG_BSSID_2
 * (bytes 4 and 5 in the low halfword, the high halfword of the first word kept); returns p[5]. */
uint32_t os_bssid_set(const uint8_t *p)
{
	uint32_t w = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;

	R32(REG_BSSID) = w;
	R32(REG_BSSID_2) = (w & 0xFFFF0000u) | p[4] | p[5] << 8;
	return p[5];
}

/* stock 0xD480778C (D48 image): as os_bssid_set for the register pair REG_OWN_ADDR / REG_OWN_ADDR_2. */
uint32_t os_own_addr_set(const uint8_t *p)
{
	uint32_t w = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;

	R32(REG_OWN_ADDR) = w;
	R32(REG_OWN_ADDR_2) = (w & 0xFFFF0000u) | p[4] | p[5] << 8;
	return p[5];
}

/* stock 0xD48005A8 (D48 image): 1 when the sum of the n bytes at p is 1 modulo 256 (0 for n <= 0). */
uint32_t os_sum_is1(const uint8_t *p, int32_t n)
{
	uint32_t s = 0;
	int32_t i;

	for (i = 0; i < n; i++)
		s += p[i];
	return (s & 0xFF) == 1;
}

/* stock 0xD4806874 (D48 image): load the registers REG_SLOT (the word +0xDC of p) and 0x8000A680.. 0x8000A698 (words
 * +0x64, +0x74 .. +0xC4 of p times the word +0xDC plus the register REG_SIFS) and 0x8000A69C (+0xD4 likewise);
 * returns 1. */
uint32_t os_access_waits_set(const uint32_t *p)
{
	const uint32_t r = REG_SIFS;
	uint32_t k;

	R32(REG_SLOT) = p[0xDC / 4];
	for (k = 0; k < 7; k++) {
		uint32_t add = R32(r);

		R32(REG_AIFS(k)) = p[(0x64 + 0x10 * k) / 4] * p[0xDC / 4] + add;
	}
	R32(REG_AIFS(7)) = p[0xD4 / 4] * p[0xDC / 4] + R32(r);
	return 1;
}

/* stock 0xD4806F3C (D48 image): BSS_HIGHEST and BSS_HIGHEST_16 from REG_BSS_MAP; bits 2 and 1 of the register REG_FILTER_CTRL say which are not 0 (bit 1 is never
 * cleared). Returns the register. */
uint32_t os_iface_highest(void)
{
	uint32_t m, k, v;

	R8(BSS_HIGHEST) = 0;
	R8(BSS_HIGHEST_16) = 0;
	m = R32(REG_BSS_MAP);
	for (k = 0x20; k >= 0x11; k--) {
		if (m & (1u << (k - 1))) {
			R8(BSS_HIGHEST_16) = (uint8_t)k;
			break;
		}
	}
	for (k = 0x10; k != 0; k--) {
		if (m & (1u << (k - 1))) {
			R8(BSS_HIGHEST) = (uint8_t)k;
			break;
		}
	}
	v = R32(REG_FILTER_CTRL);
	if (R8(BSS_HIGHEST) != 0)
		v |= 4;
	else
		v &= ~4u;
	R32(REG_FILTER_CTRL) = v;
	if (R8(BSS_HIGHEST_16) != 0) {
		v |= 2;
		R32(REG_FILTER_CTRL) = v;
	}
	return v;
}

/* stock 0xD4806FD8 (D48 image): no beacon for the interfaces above the last one that is on; without BSS_SLOTS_20, REG_BSS_SLOTS = the number of slots, less
 * one. Returns what the stock left in r0. */
uint32_t os_beacon_slots_trim(void)
{
	uint32_t n = R8(BSS_HIGHEST);

	if (R8(BSS_SLOTS_20) != 0) {
		if (n < 0x10) {
			do {
				R32(REG_BEACON_MAP) = R32(REG_BEACON_MAP) & ~(1u << n);
				n = (n + 1) & 0xFF;
			} while (n < 0x10);
		}
		return n;
	}
	if (n > 4) {
		if (n < 8) {
			do {
				R32(REG_BSS_GROUP) = R32(REG_BSS_GROUP) & ~(1u << n);
				n = (n + 1) & 0xFF;
			} while (n < 8);
		}
		R32(REG_BSS_SLOTS) = 7;
		return 7;
	}
	if (n > 2) {
		if (n < 4) {
			do {
				R32(REG_BSS_GROUP) = R32(REG_BSS_GROUP) & ~(1u << n);
				n = (n + 1) & 0xFF;
			} while (n < 4);
		}
		R32(REG_BSS_SLOTS) = 3;
		return 3;
	}
	if (n > 1) {
		R32(REG_BSS_SLOTS) = 1;
		return n;
	}
	R32(REG_BSS_SLOTS) = 0;
	return 0;
}

/* stock 0xD48077D8 (D48 image): the length (at most 32) of the string s goes to the register REG_SSID_LEN and its 32 bytes
 * to the eight registers REG_SSID.. as little-endian words; a null s only clears the length.  Returns s. */
uint32_t os_ssid_regs_set(const uint8_t *s)
{
	uint32_t n, k;

	if (s == 0) {
		R32(REG_SSID_LEN) = 0;
		return 0;
	}
	for (n = 0; n < 0x20; n++) {
		if (s[n] == 0)
			break;
	}
	R32(REG_SSID_LEN) = n;
	for (k = 0; k < 0x20; k += 4)
		R32(REG_SSID + k) = s[k] | s[k + 1] << 8 | s[k + 2] << 16 | (uint32_t)s[k + 3] << 24;
	return (uint32_t)(uintptr_t)s;
}

/* stock 0xD48078D8 (D48 image): index (0..31) of the 6-byte address s in the table at OWN_ADDRS (byte k of entry i at
 * +4 + 32 * k + i), 0 when absent (and for entry 0). */
uint32_t os_addr_find(const uint8_t *s)
{
	uint32_t i, k;

	for (i = 0; i < 0x20; i++) {
		for (k = 0; k < 6; k++) {
			if (s[k] != R8(OWN_ADDRS + 4 + 0x20 * k + i))
				break;
		}
		if (k == 6)
			return i;
	}
	return 0;
}

/* stock 0xD4807D10 (D48 image): with c nonzero the six bytes of entry R8(OWN_ADDR_OF + d) of the table of
 * os_addr_find into dst (returns the table address of the last byte read, +0xA4 into the entry),
 * else the registers REG_OWN_ADDR / REG_OWN_ADDR_2 as six bytes (returns dst). */
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d)
{
	uint32_t v, k;

	if (c == 0) {
		v = R32(REG_OWN_ADDR);
		dst[0] = (uint8_t)v;
		dst[1] = (uint8_t)(v >> 8);
		dst[2] = (uint8_t)(v >> 16);
		dst[3] = (uint8_t)(v >> 24);
		v = R32(REG_OWN_ADDR_2);
		dst[4] = (uint8_t)v;
		dst[5] = (uint8_t)(v >> 8);
		return (uint32_t)(uintptr_t)dst;
	}
	v = OWN_ADDRS + R8(OWN_ADDR_OF + d);
	for (k = 0; k < 6; k++)
		dst[k] = R8(v + 4 + 0x20 * k);
	return v + 0xA4;
}

/* stock 0xD480A434 (D48 image): remove the node n from the circular list l = {head, tail, count} (the node after the
 * tail is the head): the predecessor is searched from the tail, head / tail follow, n's link is cleared and the count
 * decremented.  Returns 0, or -1 when n is not in the list. */
uint32_t os_list_del(uint32_t *l, uint32_t *n)
{
	uint32_t cnt = l[2], p, nx, i;

	if (cnt == 1) {
		l[0] = 0;
		l[1] = 0;
	} else {
		p = l[1];
		i = 0;
		for (;;) {
			nx = *(volatile uint32_t *)(uintptr_t)p;
			if (nx == (uint32_t)(uintptr_t)n)
				break;
			if (!(cnt - 1 > i))
				return 0xFFFFFFFFu;
			p = nx;
			i++;
		}
		*(volatile uint32_t *)(uintptr_t)p = n[0];
		if (l[0] == (uint32_t)(uintptr_t)n)
			l[0] = n[0];
		if (l[1] == (uint32_t)(uintptr_t)n)
			l[1] = p;
	}
	n[0] = 0;
	l[2] = l[2] - 1;
	return 0;
}

/* ------------------------------------------------------------------ 0x311C */
/* stock 0x311C: the waits on the air go to the registers, for a station at km (negative: the distance does not change): slot, SIFS, the AIFS of the queues,
 * the time after which an answer
 * is missing. TEST_EDCA: the second queue takes the one of the test. Returns CFG_ACCESS_US. */
uint32_t os_timing(int32_t km)
{
	const uint32_t air = AIR_SLOT;
	uint32_t slot, sifs, v;

	if (km >= 0) {
		int32_t x = (int32_t)((uint32_t)km * 20u);
		int32_t hi = (int32_t)(((int64_t)0x55555556 * x) >> 32);

		R16(AIR_DISTANCE) = (uint16_t)(hi - (hi >> 31));	/* 20 km / 3 */
		if (R8(BOARD_ONE_7) == 0)
			R16(AIR_SLOT_MORE) = 0;
	}
	slot = (R16(air) + R16(AIR_SLOT_MORE)) & 0xFFFF;
	R16(AIR_SLOT_USED) = (uint16_t)slot;
	R32(REG_SLOT) = slot;
	sifs = R16(AIR_SIFS);
	R32(REG_PIFS) = sifs + slot;
	R32(REG_EIFS) = R16(AIR_SLOWEST_ACK) + 2 * slot + 2 * sifs;
	R32(REG_AIFS(1)) = R16(AIR_AIFSN) * slot + sifs;
	R32(REG_AIFS(2)) = R16(AIR_AIFSN + 2) * slot + sifs;
	R32(REG_AIFS(3)) = R16(AIR_AIFSN + 4) * slot + sifs;
	v = R16(AIR_AIFSN + 6) * slot + sifs;
	R32(REG_AIFS(4)) = v;
	R32(REG_AIFS(0)) = v;
	R32(REG_AIFS(7)) = v;
	R32(REG_AIFS(5)) = v;
	if (R32(TEST_EDCA) != 0)
		R32(REG_AIFS(2)) = R32(TEST_AIFS);
	R32(MAC_REGS + 0x1170) = 0x80;
	R32(REG_WAIT_2) = R16(AIR_DISTANCE) + 0xA0u;
	R32(REG_WAIT_3) = R16(AIR_DISTANCE) + 0x19Eu;
	R32(REG_WAIT_1) = R16(AIR_DISTANCE) + 0xA0u;
	v = ((R32(REG_CW_MIN(3)) * slot) >> 1) + 2 * slot + sifs;
	R32(CFG_ACCESS_US) = v;
	return v;
}

/* ------------------------------------------------------------------ 0x1D674 */
/* stock 0x1D674: clear the word STA_ADDR_COUNT and fill the indirect register table through the command port REG_STA_ADDR_CMD (data
 * words REG_STA_ADDR / REG_STA_ADDR_2, every command waited on until bit 31 of the port clears): commands 0x20000 | i (data 0)
 * and the bytes STA_ADDR_OF + i (0xFF) / STA_ADDR_ENTRIES + i (0) for i < 0x80, commands 0x60000 | i (data 0) for 1 <= i < 0x20,
 * command 0x320000 (data 0xFFF), then per i in 1..0x1F the commands 0x60000 | i (data 0, 0x80000) and 0xA0000 | i (data
 * 0x7FF, 0).  Returns the port address. */
uint32_t os_sta_addr_regs_clear(void)
{
	uint32_t i;

	R32(STA_ADDR_COUNT) = 0;
	for (i = 0; i < 0x80; i++) {
		R32(REG_STA_ADDR) = 0;
		R32(REG_STA_ADDR_2) = 0;
		R32(REG_STA_ADDR_CMD) = i | 0x20000;
		while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
			;
		R8(STA_ADDR_OF + i) = 0xFF;
		R8(STA_ADDR_ENTRIES + i) = 0;
	}
	for (i = 1; i < 0x20; i++) {
		R32(REG_STA_ADDR) = 0;
		R32(REG_STA_ADDR_2) = 0;
		R32(REG_STA_ADDR_CMD) = i | 0x60000;
		while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
			;
	}
	R32(REG_STA_ADDR) = 0xFFF;
	R32(REG_STA_ADDR_2) = 0;
	R32(REG_STA_ADDR_CMD) = 0x320000;
	while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
		;
	for (i = 1; i < 0x20; i++) {
		R32(REG_STA_ADDR) = 0;
		R32(REG_STA_ADDR_2) = 0x80000;
		R32(REG_STA_ADDR_CMD) = i | 0x60000;
		while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
			;
		R32(REG_STA_ADDR) = 0x7FF;
		R32(REG_STA_ADDR_2) = 0;
		R32(REG_STA_ADDR_CMD) = i | 0xA0000;
		while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
			;
	}
	return REG_STA_ADDR_CMD;
}

/* ------------------------------------------------------------------ 0x3F238 */
/* stock 0x3F238: the entry (RTE) of the rate of code w (RTE_CODE), the way back of os_desc_tables; 0 for a kind that does not exist */
uint32_t os_slot_addr(uint32_t w)
{
	uint32_t r2 = (w >> 2) & 3, ip = (w >> 8) & 3, r3 = (w >> 4) & 0xF, r1 = 0, t = w & 0xC000;

	if (t == 0) {
		r1 = (w >> 4) & 0xF;
		if (r1 < 8) {
			r1 = r1 + r2 * 8;
			if (w & 0x400)
				r1 += 0x20;
		} else {
			r1 = r1 + 0x38;
			if (w & 0xC)
				r1 += 8;
		}
		return RATES_LEGACY + r1 * 32;
	}
	if (t == 0x4000) {
		if (w & 0x80) {
			r1 = 0x1C0;
		} else {
			if (w & 0x800) {
				r1 = (w & 0xC) ? 0x1A0 : 0x180;
			} else {
				if (w & 0x400)
					r1 = 0xC0;
				if (w & 0xC)
					r1 += 0x60;
				r1 += ip << 5;
			}
			r1 += r3 << 2;
		}
		if (!(w & 1))
			r1 += 2;
		if (!(w & 2))
			r1 += 1;
		return RATES_HT + r1 * 32;
	}
	if (t != 0x8000)
		return 0;
	if (w & 0x800) {
		r1 = 0x3C0;
		r2 = r2 + (r2 << 2);
	} else {
		if (w & 0x400)
			r1 = 0x1E0;
		r1 += (r2 * 15) << 3;
		r2 = ip + (ip << 2);
	}
	r1 += r2 << 3;
	r1 += r3 << 2;
	if (!(w & 1))
		r1 += 2;
	if (!(w & 2))
		r1 += 1;
	return RATES_VHT + r1 * 32;
}

/* ------------------------------------------------------------------ 0xD480A574 */
/* stock 0xD480A574 (D48 image): the timer p of ThreadX does not run on the processors of the map v (bits 0 and 1). Returns 0, or 0x15 (TX_TIMER_ERROR)
 * when p is not a timer: its first word is its mark, 0x4154494D. */
uint32_t os_timer_core_exclude(uint32_t p, uint32_t v)
{
	uint32_t t, w;

	if (p == 0)
		return 0x15;
	t = R32(p);
	if (t != 0x4154494D)
		return 0x15;
	w = STOCK(ROM_PROTECT, uint32_t (*)(uint32_t))(t);
	R32(p + 0x24) = (R32(p + 0x24) & ~3u) | (v & 3);
	STOCK(ROM_UNPROTECT, uint32_t (*)(uint32_t))(w);
	return 0;
}
