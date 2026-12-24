/* cmd_reply.c - what the host commands read back, their replies */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "mem_pool.h"

/* ------------------------------------------------------------------ 0xA474 */
/* stock 0xA474: switch the 0x8000A8xx clock block on (on != 0, with the word +0x50 of the record p shifted into the
 * 0xF10001 pattern of the register REG_RADIO_CTRL_3) or off; the two byte-wide fields at 0xA00040A8 / 0xA00044FC (read only
 * when the word IO_READ_ON is set, written only when the word IO_WRITE_ON is set) follow.  Returns 1. */
uint32_t os_radio_clock_set(const uint8_t *p, uint32_t on)
{
	const uint32_t w = R32(IO_WRITE_ON), e = R32(IO_READ_ON);
	const uint32_t r2 = REG_RADIO_CTRL, ip = r2 - 0x11C, r3 = r2 | (r2 >> 23), r4 = MAC_REGS + 0x88C, r8 = RADIO_REGS + 0xAC;
	const uint32_t r6 = r8 & (uint32_t)((int32_t)r2 >> 28), r7 = r8 + 0x450;
	uint32_t v, k = 0xF10001;

	if (on) {
		v = R32((uintptr_t)p + 0x50);
		R32(r3) = (k | (v << 4)) | R32(r3);
		R32(r4) = R32(r4) | 3;
		R32(r3) = (R32(r3) & ~0x2000u) | 0x20000000u;
		R32(r2) = R32(r2) & ~0x380u;
		v = R32(r2) | 0x2000;
		R32(r2) = v;
		R32(ip) = ~(k << 15) & R32(ip);
		v = e ? (R32(r6) & 0xFF) : 0;
		if (w)
			R32(r6) = v | 8;
		if (w)
			R32(r8) = 0xE0;
		v = e ? (R32(r7) & 0xFF) : 0;
		if (w)
			R32(r7) = (v & ~0xF0u) | 0x60;
		return 1;
	}
	R32(r4) = R32(r4) & ~3u;
	R32(r3) = R32(r3) & 0xFF0FFF0Fu;
	R32(r3) = R32(r3) & ~0x20000000u;
	R32(ip) = R32(ip) | 0x80008000u;
	R32(r2) = R32(r2) & ~0x2000u;
	v = e ? (R32(r6) & 0xFF) : 0;
	if (w)
		R32(r6) = v & ~8u;
	if (w)
		R32(r8) = 0xC0;
	v = e ? (R32(r7) & 0xFF) : 0;
	if (w)
		R32(r7) = v & ~0xF0u;
	R32(REG_RESTART) = R32(REG_RESTART) | 2;
	return 1;
}

/* ------------------------------------------------------------------ 0x1D9E0 */
/* stock 0x1D9E0: remove the entry (32-bit key k = bytes 0..3, 16-bit key h = bytes 4..5 of the record p) from the
 * 128-slot hardware table REG_STA_ADDR (selected through the command register REG_STA_ADDR_CMD, bit 31 = busy) and from the
 * index list STA_ADDR_ENTRIES (count at STA_ADDR_COUNT, reverse map STA_ADDR_OF): the first slot of the list whose pair equals (k, h) is
 * overwritten with the saved words REG_OWN_ADDR / REG_OWN_ADDR_2, marked 0xFF in the reverse map, and the list is closed up.
 * Then the 31 slots 1..31 of the second bank are cleared when they hold (k, h) too.  Returns 1 when nothing was
 * removed (or the slot 0x80), 0 when the second bank was scanned. */
uint32_t os_sta_addr_reg_remove(const uint8_t *p)
{
	const uint32_t cmd = REG_STA_ADDR_CMD, d0 = REG_STA_ADDR, d1 = REG_STA_ADDR_2, tabs = STA_ADDR_ENTRIES, map = STA_ADDR_OF;
	const uint32_t k = p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24), h = p[4] | (p[5] << 8);
	uint32_t w0 = R32(REG_OWN_ADDR), w1 = R32(REG_OWN_ADDR_2) & 0xFFFF, n = R32(STA_ADDR_COUNT), i, j, m, ip, a, b, c;

	if (n == 0)
		return 1;
	for (i = 0; i < n; i++) {
		ip = R8(tabs + i);
		R32(cmd) = ip | 0x10000;
		while (R32(cmd) & 0x80000000u)
			;
		a = R32(d0);
		b = R32(d1);
		if (a == k && h == (b & 0xFFFF))
			break;
	}
	if (i >= n)
		return 1;
	i &= 0xFF;
	R32(d0) = w0;
	R32(d1) = w1;
	R32(cmd) = ip | 0x20000;
	while (R32(cmd) & 0x80000000u)
		;
	R8(map + ip) = 0xFF;
	if (i == 0x80)
		return 1;
	m = n - 1;
	R32(STA_ADDR_COUNT) = m;
	for (j = i; j < m; j++) {
		a = R8(tabs + j + 1);
		R8(tabs + j) = (uint8_t)a;
		R8(map + a) = (uint8_t)j;
	}
	for (j = 1; j <= 0x1F; j++) {
		R32(d0) = 1u << j;
		R32(d1) = 0;
		R32(cmd) = 0x160000;
		while (R32(cmd) & 0x80000000u)
			;
		c = j | 0x40000;
		R32(cmd) = c | 0x10000;
		while (R32(cmd) & 0x80000000u)
			;
		a = R32(d0);
		b = R32(d1);
		if (a == k && (b & 0xFFFF) == h) {
			R32(d0) = a;
			R32(d1) = b & ~0x40000u;
			R32(cmd) = c | 0x20000;
			while (R32(cmd) & 0x80000000u)
				;
		}
		R32(d0) = 0;
		R32(d1) = 0;
		R32(cmd) = 0x160000;
		while (R32(cmd) & 0x80000000u)
			;
	}
	return 0;
}

/* ------------------------------------------------------------------ 0x2A804 */
/* stock 0x2A804: when the halfword CHIP_REVISION is below 3, note the request (byte REQUEST_0 for 0, + 2 otherwise)
 * and, when the other request is not pending, save the registers 0x8000A478 / 0x8000A47C in the words REQUEST_KEPT /
 * + 0x18, set / clear them (all ones / 0xFFFDFFDF, the second one with the IRQs masked) and set the ten low bits of
 * REG_REQUEST, waiting until the same ten bits of REG_REQUEST_ACK read back set.  Returns the stock r0 of each path. */
uint32_t os_req(uint32_t a)
{
	const uint32_t rg = MAC_REGS + 0x478, rg2 = rg | (rg >> 29);
	uint32_t t, o, v;

	if (*(volatile uint16_t *)(CHIP_REVISION) >= 3)
		return a;
	if (a != 0) {
		R8(REQUEST_1) = 1;
		t = R8(REQUEST_0);
		if (t != 0) {
			t = R8(REQUEST_1);
			if (t != 0)
				return t;
		}
	} else {
		R8(REQUEST_0) = 1;
		t = R8(REQUEST_1);
		if (t != 0)
			return t;
	}
	R32(REQUEST_KEPT) = R32(rg);
	R32(REQUEST_KEPT_2) = R32(rg2);
	R32(rg) = 0xFFFFFFFFu;
	o = cpsr_read();
	R32(rg2) = 0xFFFDFFDFu;
	cpsr_write_c(o | 0xC0);
	R32(REG_REQUEST) = R32(REG_REQUEST) | 0x3FF;
	do {
		v = R32(REG_REQUEST_ACK) & 0x3FF;
	} while (v != 0x3FF);
	cpsr_write_c(o);
	return v;
}

/* ------------------------------------------------------------------ 0x307E0 */
/* stock 0x307E0: reset the node p (words +0x24 / +0x28 = -1; when its word +0x6C is 1 it is chained on the head
 * TX_LEVEL_LIST, which then points to it).  An active node (+0x1C, +0x68 both 1, owner +0 and halfword +0x90 set) is
 * either put on the list TX_REAP_LIST (IRQs masked; byte +0x10 becomes 3 when it was 0 or 1) when the halfword does
 * not exceed the ticks (in 4096) since the owner's word +0x1C, or hashed (ticks + halfword, 10 bits) into the table whose base is
 * the word TX_WHEEL.  Returns p. */
uint32_t os_mu_unit_reset(uint8_t *p)
{
	uint32_t pp = (uint32_t)(uintptr_t)p, o, t, h, tk, q, own;

	R32(pp + TXQ_FULL_FRAMES) = 0xFFFFFFFFu;
	R32(pp + TXQ_FULL_WORDS) = 0xFFFFFFFFu;
	if (R32(pp + TXQ_LEVEL_NEXT) == 1) {
		q = TX_LEVEL_LIST;
		R32(pp + TXQ_LEVEL_NEXT) = R32(q);
		R32(q) = pp;
	}
	if (R32(pp + TXQ_FRAMES) != 1 || R32(pp + TXQ_AGE_NEXT) != 1)
		return pp;
	own = R32(pp + TXQ_FIRST);
	h = *(volatile uint16_t *)(pp + TXQ_AGE_MAX);
	if (own == 0 || h == 0)
		return pp;
	t = R32(own + CELL_TIME);
	tk = R32(CLOCK_US) - t;
	if (h <= (tk >> 12)) {
		o = cpsr_read();
		cpsr_write_c(o | 0xC0);
		if (R8(pp + TXQ_REAP) == 0) {
			R32(pp + TXQ_REAP_NEXT) = R32(TX_REAP_LIST);
			R32(TX_REAP_LIST) = pp;
		}
		if (R8(pp + TXQ_REAP) < 2)
			R8(pp + TXQ_REAP) = 3;
		cpsr_write_c(o);
		return pp;
	}
	q = R32(TX_WHEEL) + (((h + (t >> 12)) & 0x3FF) << 2);
	R32(pp + TXQ_AGE_NEXT) = R32(q);
	R32(q) = pp;
	return pp;
}

/* ------------------------------------------------------------------ 0x30E40 */
/* stock 0x30E40: release the node p when its byte +1 is set (else return -1): the pending chain +0x28 (nodes linked
 * through +0x70, each pushed on the list +8 of its word +0x84 whose bits +0x10 go to the halfword QUEUES_READY when
 * it was empty) is emptied together with the word +0x30; a node with the byte +0x34 set only gets the byte +1 = 2
 * (returns 1); otherwise the three records +0xC / +8 / +4 are detached and cleared (words +0xF8 / +0x2C, bytes +0x2A /
 * +0x27, and the byte +0x4BD of the 0x133-word row of their halfword +0x18 in the table RATE_RECORDS), the node +0x24 is
 * detached (IRQs masked) and the byte +1 is cleared.  Returns 0. */
uint32_t os_mu_unit_free(uint8_t *p)
{
	uint32_t grp = (uint32_t)(uintptr_t)p, r1, r2, list, r5, st, o, tab, off, k;

	if (R8(grp + MUG_STATE) == 0)
		return 0xFFFFFFFFu;
	if (R32(grp + MUG_CURRENT) != 0) {
		r2 = R32(grp + MUG_FIRST);
		R32(grp + MUG_FIRST) = 0;
		R32(grp + MUG_CURRENT) = 0;
		while (r2 != 0) {
			r1 = r2;
			r2 = R32(r1 + TXQ_READY_NEXT);
			list = R32(r1 + TXQ_READY_LIST);
			R32(r1 + TXQ_READY_NEXT) = R32(list + RLIST_FIRST);
			if (R32(list + RLIST_FIRST) == 0) {
				R32(list + RLIST_LAST) = r1;
				r5 = *(volatile uint16_t *)(QUEUES_READY) | *(volatile uint16_t *)(list + 0x10);
				*(volatile uint16_t *)(QUEUES_READY) = (uint16_t)r5;
			}
			R32(list + RLIST_FIRST) = r1;
		}
	}
	if (R8(grp + MUG_UNDER_WAY) != 0) {
		R8(grp + MUG_STATE) = 2;
		return 1;
	}
	tab = R32(RATE_RECORDS);
	for (k = 0; k < 3; k++) {
		off = k == 0 ? 0xC : (k == 1 ? 8 : 4);
		st = R32(grp + off);
		if (st != 0) {
			R32(st + STN_GROUP) = 0;
			R32(grp + off) = 0;
			R8(st + STN_GROUP_COUNT) = 0;
			R8(st + STN_GROUP_ID) = 0;
			R32(st + STN_GROUP_LOW) = 0;
			R8(tab + (R16(st + STN_NUMBER) * 0x133 << 2) + RCT_SIZE + RCT_MEMBERS) = 0;
		}
	}
	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	r2 = R32(grp + MUG_PORT);
	if (r2 != 0) {
		R32(r2 + MUP_GROUP) = 0;
		R32(grp + MUG_PORT) = 0;
	}
	cpsr_write_c(o);
	R8(grp + MUG_STATE) = 0;
	return 0;
}

/* ------------------------------------------------------------------ 0x36304 / 0x36378 / 0x363E4 */
/* The three reply writers of the host command dispatcher: the 8-byte reply header at q (halfword +6 = result, +7 = 0
 * / 1) is pushed to the host address p through the DMA channel 3 (os_chan_cmd_bank0, mode 2), then the command word
 * of the header gets bit 15 (0x8000) and its first 4 bytes are pushed again. */
static uint32_t reply_tail(uint32_t p, uint8_t *q)
{
	uint32_t c = q[0] | (q[1] << 8);

	c |= 0x8000;
	q[0] = (uint8_t)c;
	q[1] = (uint8_t)(c >> 8);
	return os_chan_cmd_bank0(3, p, (uint32_t)(uintptr_t)q, 4, 2);
}

/* stock 0x36304: the result byte (+6) and the flag (+7) cleared, the length of the reply taken from the bytes +2 / +3 */
uint32_t os_reply_varlen(uint32_t p, uint8_t *q)
{
	q[6] = 0;
	q[7] = 0;
	os_chan_cmd_bank0(3, p, (uint32_t)(uintptr_t)q, q[2] | (q[3] << 8), 2);
	return reply_tail(p, q);
}

/* stock 0x36378: as os_reply_varlen for the fixed length 8, result 0 */
uint32_t os_reply_ok(uint32_t p, uint8_t *q)
{
	q[6] = 0;
	q[7] = 0;
	os_chan_cmd_bank0(3, p, (uint32_t)(uintptr_t)q, 8, 2);
	return reply_tail(p, q);
}

/* stock 0x363E4: as os_reply_ok with result 1 */
uint32_t os_reply_fail(uint32_t p, uint8_t *q)
{
	q[6] = 1;
	q[7] = 0;
	os_chan_cmd_bank0(3, p, (uint32_t)(uintptr_t)q, 8, 2);
	return reply_tail(p, q);
}

/* ------------------------------------------------------------------ 0x33434 */
/* stock 0x33434 (returns a): with the IRQs masked: the halfword QUEUES_ENABLED becomes a and the bits that changed are or-ed into
 * the halfword +0x40. */
uint32_t os_queues_enabled_set(uint32_t a)
{
	uint32_t o = cpsr_read(), old, c;

	cpsr_write_c(o | 0xC0);
	old = *(volatile uint16_t *)(QUEUES_ENABLED);
	c = *(volatile uint16_t *)(QUEUES_SWITCHED);
	*(volatile uint16_t *)(QUEUES_ENABLED) = (uint16_t)a;
	*(volatile uint16_t *)(QUEUES_SWITCHED) = (uint16_t)(c | (old ^ a));
	cpsr_write_c(o);
	return a;
}

/* ------------------------------------------------------------------ 0x397D0 */
/* stock 0x397D0: the rates of an interface, from its parameters b (APB), become the two elements of rates of the beacons: BCN_RATES has the 8 first ones,
 * BCN_RATES_MORE the others; a basic rate
 * has its bit 7 set. Only the rates of BCN_LEGACY_RATES count. The basic ones end at the first byte that is no rate, the others skip it. The slowest and the
 * fastest of each list are kept too
 * (BCN_BASIC_LOW and the seven words that follow).
 * Returns the r0 of the stock, that no caller reads. */
uint32_t os_bss_rates_load(const uint8_t *p)
{
	const uint32_t basic = BCN_BASIC_KNOWN, all = BCN_RATES_KNOWN, ie = BCN_RATES, more = BCN_RATES_MORE;
	const uint32_t b = (uint32_t)(uintptr_t)p;
	uint32_t known[13], i, j, k, basics, rates, v, low, high, low_at, high_at, n, in_more, in_ie, rate, to, ret;
	const uint32_t legacy = BCN_LEGACY_RATES;

	R32(BCN_BASIC_LOW) = 108;
	R32(BCN_BASIC_HIGH) = 2;
	R32(BCN_BASIC_LOW_AT) = 0;
	R32(BCN_BASIC_HIGH_AT) = 0;
	os_memset_std((uint8_t *)basic, 0, 14);
	os_memset_std((uint8_t *)all, 0, 14);
	low_at = R32(BCN_BASIC_LOW_AT);
	low = R32(BCN_BASIC_LOW);
	high = R32(BCN_BASIC_HIGH);
	high_at = R32(BCN_BASIC_HIGH_AT);
	for (k = 0; k < 13; k++)
		known[k] = *(volatile uint16_t *)(legacy + 2 * k);
	for (i = 0; i < 14; i++) {
		v = R8(b + APB_BASIC_RATES + i);
		if (v - 2 > 0x7D)
			break;
		for (k = 0; k < 13; k++)
			if (known[k] == v)
				break;
		if (k == 13)
			continue;
		R8(basic + i) = (uint8_t)v;
		if (v <= low) {
			low = v;
			low_at = k;
		}
		if (v >= high) {
			high = v;
			high_at = k;
		}
	}
	basics = i;
	R32(BCN_BASIC_HIGH) = high;
	R32(BCN_BASIC_LOW_AT) = low_at;
	R32(BCN_BASIC_LOW) = low;
	R32(BCN_BASIC_COUNT) = basics;
	R32(BCN_RATES_LOW_AT) = 0;
	R32(BCN_BASIC_HIGH_AT) = high_at;
	R32(BCN_RATES_LOW) = 108;
	R32(BCN_RATES_HIGH) = 2;
	R32(BCN_RATES_HIGH_AT) = 0;
	low = 108;
	high = 2;
	low_at = 0;
	high_at = 0;
	for (j = 0; j < 14; j++) {
		v = R8(b + APB_RATES + j);
		if (v - 2 > 0x7D)
			continue;
		for (k = 0; k < 13; k++)
			if (known[k] == v)
				break;
		if (k == 13)
			continue;
		R8(all + j) = (uint8_t)v;
		if (v <= low) {
			low = v;
			low_at = k;
		}
		if (v >= high) {
			high = v;
			high_at = k;
		}
	}
	rates = j;
	R32(BCN_RATES_HIGH) = high;
	R32(BCN_RATES_COUNT) = rates;
	R32(BCN_RATES_HIGH_AT) = high_at;
	R32(BCN_RATES_LOW) = low;
	R32(BCN_RATES_LOW_AT) = low_at;
	os_memset_std((uint8_t *)ie, 0, 10);
	os_memset_std((uint8_t *)more, 0, 10);
	ret = 1;
	R8(ie + IE_ID) = 1;
	R8(more + IE_ID) = 0x32;
	in_more = 0;
	in_ie = 0;
	rates = R32(BCN_RATES_COUNT);
	basics = R32(BCN_BASIC_COUNT);
	for (j = 0; j < rates; j++) {
		rate = R8(all + j);
		if (rate == 0)
			continue;
		ret = 0;
		n = 0;
		for (; n < basics; n++) {
			v = R8(basic + n);
			if (rate != v)
				continue;
			if (in_ie < 8) {
				to = ie + in_ie;
				in_ie++;
			} else {
				to = more + in_more;
				in_more++;
			}
			R8(to + IE_BODY) = (uint8_t)(rate | 0x80);
			break;
		}
		if (n == basics) {
			if (in_ie < 8) {
				ret = ie + in_ie;
				in_ie++;
			} else {
				ret = more + in_more;
				in_more++;
			}
			R8(ret + IE_BODY) = (uint8_t)rate;
		} else {
			ret = n;
		}
	}
	R8(ie + IE_BYTES) = (uint8_t)in_ie;
	R8(more + IE_BYTES) = (uint8_t)in_more;
	return ret;
}

/* ------------------------------------------------------------------ 0x42D8C */
/* the stock rounds a quotient up to a multiple of 4 */
static inline uint32_t up4(uint32_t q)
{
	return (q & 3) ? q + 4 - (q & 3) : q;
}

/* the descriptor word of the table lookup os_rate_speed: mode (bits 0..1), index (bits 4..5 / 8..14), bit 6 */
#define DESC(s) os_rate_speed(&(s))
#define KBITS(bytes) ((bytes) * 8u * 1000)	/* by a speed in kbit/s: microseconds; by microseconds: kbit/s */

/* stock 0x42D8C: the kbit/s of data that each rate brings when nothing is lost (RATE_GOODPUT_): the bits of the frames over the microseconds they take with
 * their preamble, the wait before and the answer. Legacy: one frame of
 * 1472 bytes. HT and VHT: units of five. The speeds come from os_rate_speed; a VHT rate that does not exist brings 0; one with the short guard interval that
 * would bring as much as with the long one gets 5 more. Returns 4. */
uint32_t os_rate_goodput_init(void)
{
	uint32_t s = 0, d, q, r5, r7, r1, t, i, a, b, c, idx, n, fp, e;

	for (i = 0; i < 14; i++) {
		s = (s & ~0x43u & ~(0x7Fu << 8)) | ((i & 0x7F) << 8);
		d = DESC(s);
		if (i < 5) {
			q = ROM_UDIV(KBITS(14), d);
			r5 = ROM_UDIV(KBITS(1534), d) + 0x1BE;
			R32(RATE_GOODPUT_LEGACY + 4 * i) = ROM_UDIV(KBITS(1472), q + r5 + 0x6A);
		} else {
			q = up4(ROM_UDIV(KBITS(17), d));
			r5 = up4(ROM_UDIV(KBITS(1537), d)) + 0x51;
			R32(RATE_GOODPUT_LEGACY + 4 * i) = ROM_UDIV(KBITS(1472), q + r5 + 0x24);
		}
	}
	s = (s & ~3u) + 1;
	for (i = 0; i < 0x18; i++) {
		s = (s & ~(0x7Fu << 8)) | ((i & 0x7F) << 8);
		s &= ~0x30u;
		for (e = 0; e < 2; e++) {
			d = DESC(s);
			q = up4(ROM_UDIV(KBITS(7537), d));
			r7 = q + 0x55;
			t = ROM_UDIV(0xC80, q + 0x65);
			r1 = t ? t : 1;
			q = ROM_UDIV(0x2D + (r1 << 4), r1);
			R32(RATE_GOODPUT_HT + 8 * i + 4 * e) = ROM_UDIV(KBITS(5 * 1472), q + r7);
			if (e == 0)
				s = (s & ~0x30u) + 0x10;
		}
	}
	s = (s & ~3u) + 2;
	for (a = 0; a < 4; a++) {
		for (b = 0; b < 3; b++) {
			for (c = 0; c < 10; c++) {
				s = (s & ~(0x3u << 4)) | (a << 4);
				s = (s & ~(0x7Fu << 8)) | (((c | (b << 4)) & 0x7F) << 8);
				s &= ~0x40u;
				for (e = 0; e < 2; e++) {
					d = DESC(s);
					fp = (s >> 8) & 0x7F;
					idx = (((((s >> 4) & 3) * 3 + ((fp >> 4) & 3)) * 5 * 2 + ((s >> 8) & 0xF)) * 2) + ((s >> 6) & 1);
					if (d == 0) {
						R32(RATE_GOODPUT_VHT + 4 * idx) = 0;
					} else {
						q = up4(ROM_UDIV(KBITS(7537), d)) + (((fp >> 4) & 3) << 2);
						n = q + 0x40;
						t = ROM_UDIV(0xC80, q + 0x50);
						r1 = t ? t : 1;
						q = ROM_UDIV(0x2D + (r1 << 4), r1);
						R32(RATE_GOODPUT_VHT + 4 * idx) = ROM_UDIV(KBITS(5 * 1472), q + n);
					}
					if (e == 0)
						s |= 0x40;
				}
				if ((idx & 1) && R32(RATE_GOODPUT_VHT + 4 * idx) != 0 && R32(RATE_GOODPUT_VHT + 4 * idx - 4) != 0 &&
				    R32(RATE_GOODPUT_VHT + 4 * idx) == R32(RATE_GOODPUT_VHT + 4 * idx - 4))
					R32(RATE_GOODPUT_VHT + 4 * idx) = R32(RATE_GOODPUT_VHT + 4 * idx) + 5;
			}
		}
	}
	return 4;
}

/* ------------------------------------------------------------------ 0x3EB74 */
/* stock 0x3EB74: an accounting record of n words for the host (mem_pool.h), with the interrupts masked. Returns it. */
uint32_t os_acnt_alloc(uint32_t n)
{
	uint32_t o = cpsr_read(), b;

	cpsr_write_c(o | 0xC0);
	b = blk_get(n);
	cpsr_write_c(o);
	return b;
}

/* ---- the table builder 0x3F844 (a callee of the host-command dispatcher 0x36454) */

uint32_t os_power_codes_set(const uint8_t *t, uint32_t n);
void os_code_table_clear(void);
uint32_t os_code_table_reset(void);

#define T0 0x55878u			/* the descriptor pointers (0x27 words) used when the flag byte is 1 */
#define T1 0x55914u			/* the other descriptor pointers (T0 + 0x9C) */

/* The values of the list d (GNS) are added to the words at r4 (CWL), each with CBC_HIGH and the byte i of CBC_VALUES of the record a above it. The first one alone when
 * they are odd, then two by two, as the stock does. */
static void put_rec(uint32_t r4, uint32_t d, uint32_t a, uint32_t i)
{
	uint32_t h = R16(d + GNS_COUNT), j = h & 1, w;

	if (h != 0 && j != 0) {
		uint32_t hi = R8(a + CBC_HIGH), b = R8(a + i + CBC_VALUES), v = R16(d + GNS_VALUES), n = R16(r4 + CWL_COUNT);

		w = (hi << 24) | (b << 16) | v;
		R32(r4 + 4 * n + CWL_WORDS) = w;
		R16(r4 + CWL_COUNT) = R16(r4 + CWL_COUNT) + 1;
	}
	h = R16(d + GNS_COUNT);
	if ((int32_t)h > (int32_t)j) {
		do {
			uint32_t hi = R8(a + CBC_HIGH), b = R8(a + i + CBC_VALUES), v, n;

			v = R16(d + 2 * j + GNS_VALUES);
			j += 2;
			n = R16(r4 + CWL_COUNT);
			R32(r4 + 4 * n + CWL_WORDS) = (hi << 24) | (b << 16) | v;
			n = (R16(r4 + CWL_COUNT) + 1) & 0xFFFF;
			R16(r4 + CWL_COUNT) = n;
			hi = R8(a + CBC_HIGH);
			b = R8(a + i + CBC_VALUES);
			v = R16(d + 2 * (j - 2) + GNS_VALUES + 2);
			R32(r4 + 4 * n + CWL_WORDS) = (hi << 24) | (b << 16) | v;
			R16(r4 + CWL_COUNT) = R16(r4 + CWL_COUNT) + 1;
		} while ((int32_t)R16(d + GNS_COUNT) > (int32_t)j);
	}
}

/* The same for the variant without a record: the word is the value | 0x0F080000. */
static void put_plain(uint32_t r4, uint32_t d)
{
	const uint32_t k = 0x0F080000;
	uint32_t h = R16(d + GNS_COUNT), j = h & 1;

	if (h != 0 && j != 0) {
		uint32_t n = R16(r4 + CWL_COUNT), v = R16(d + GNS_VALUES);

		R32(r4 + 4 * n + CWL_WORDS) = v | k;
		R16(r4 + CWL_COUNT) = R16(r4 + CWL_COUNT) + 1;
	}
	h = R16(d + GNS_COUNT);
	if ((int32_t)h > (int32_t)j) {
		do {
			uint32_t v = R16(d + 2 * j + GNS_VALUES), n;

			j += 2;
			n = R16(r4 + CWL_COUNT);
			R32(r4 + 4 * n + CWL_WORDS) = v | k;
			n = (R16(r4 + CWL_COUNT) + 1) & 0xFFFF;
			R16(r4 + CWL_COUNT) = n;
			v = R16(d + 2 * (j - 2) + GNS_VALUES + 2);
			R32(r4 + 4 * n + CWL_WORDS) = v | k;
			R16(r4 + CWL_COUNT) = R16(r4 + CWL_COUNT) + 1;
		} while ((int32_t)R16(d + GNS_COUNT) > (int32_t)j);
	}
}

/* stock 0x3F844 (no argument; pushes r4-fp, lr, 0x44 bytes of frame; returns the result of 0x3F378): the output list L = *CSA_ONLY_SAID (halfword count at +2,
 * words from +4) is
 * emptied, then filled from the descriptor pointer tables T0 / T1 (T0 when the byte CAL_BLOB_TYPE is 1, else T1), n = 0x15 entries (0x27 when the word CUR_BAND is not 0).
 * When the byte CAL_BLOB_TYPE is set and a record of the array *CAL_LIMIT (count = the byte *0x468F0 + 7, stride 0x4C, key byte +0 = the word CUR_CHANNEL) is
 * found, each descriptor is
 * expanded with that record (put_rec) and the 0x40 bytes of its signed bytes +0x28.. are copied through 0xF194 (halfword table, CODE_TABLE).  Otherwise the
 * descriptors are expanded
 * plain (put_plain), 0xF614 and 0xF040 are called.  Last: 0x3F378(L + 4, count). */
uint32_t os_power_codes_channel(void)
{
	const uint32_t fl = CAL_BLOB_TYPE;
	uint32_t r4 = R32(HOST_BLOB) + 0xC, r0, r1, r2, r3, r6, cnt, k;
	int16_t buf[32];

	r0 = R32(CAL_BLOB_BUF);
	R16(r4 + CWL_COUNT) = 0;
	r1 = R32(CUR_BAND);
	r0 += 4;
	r6 = (r1 == 0) ? 0x15 : 0x27;
	if (R8(fl) != 0) {
		cnt = R8(r0 + 3);	/* the head of the block; the records (CBC) follow */
		r0 += 4;
		r1 = 0;
		if ((int32_t)cnt > 0) {
			r3 = R32(CUR_CHANNEL);
			for (;;) {
				if (R8(r0) == r3)
					break;
				r1++;
				r0 += CBC_SIZE;
				if (!((int32_t)cnt > (int32_t)r1))
					break;
			}
		}
		if ((int32_t)cnt > (int32_t)r1) {
			for (r2 = 0; (int32_t)r6 > (int32_t)r2; r2++) {
				r3 = (R8(fl) == 1) ? R32(T0 + 4 * r2) : R32(T1 + 4 * r2);
				put_rec(r4, r3, r0, r2);
			}
			for (k = 0; k < 0x20; k++)
				buf[k] = (int16_t)(int8_t)R8(r0 + 0x28 + k);	/* CBC_CODES */
			os_code_table_put((const uint8_t *)(uintptr_t)buf);
			return os_power_codes_set((const uint8_t *)(uintptr_t)(r4 + CWL_WORDS), R16(r4 + CWL_COUNT));
		}
	}
	for (r2 = 0; (int32_t)r6 > (int32_t)r2; r2++) {
		r1 = (R8(fl) == 1) ? R32(T0 + 4 * r2) : R32(T1 + 4 * r2);
		put_plain(r4, r1);
	}
	os_code_table_clear();
	(void)os_code_table_reset();
	return os_power_codes_set((const uint8_t *)(uintptr_t)(r4 + CWL_WORDS), R16(r4 + CWL_COUNT));
}

/* ---- the end of a received frame */

typedef void (*rq_cb)(uint32_t);

/* stock 0x2F8B4: the entry q (ROF) of a received frame is finished: the place of its decrypted copy is free (bit 15 of its length, or its own buffer goes
 * back to the function ROF_CALL, SPECIAL_BUFFER, or to RO_BUF_FREE), and so are the blocks of the frame (bit 15 of RXF_BYTES), and the entry. Returns the
 * entry that was free before it. */
uint32_t os_rx_entry_free(uint32_t q)
{
	uint32_t buf = R32(q + ROF_BUFFER), f, a, end, irq, next;

	if (!buf) {
		R16(R32(q + ROF_CLEAR)) = R16(R32(q + ROF_FRAME) + RXF_BYTES) + 0x8000;
	} else {
		R32(q + ROF_BUFFER) = 0;
		if (R8(q + ROF_SPECIAL) == SPECIAL_BUFFER) {
			end = R16(buf + ROB_CLEAR + HDR_BYTES) + buf + ROB_CLEAR + HDR_SIZE;
			for (a = (buf + ROB_CLEAR + 0x40) & ~0x1Fu; a < end; a += 0x20)
				dc_inval(a);
			((rq_cb)(uintptr_t)R32(q + ROF_CALL))(buf);
		} else {
			end = buf + ROB_SIZE;
			for (a = (buf + ROB_CLEAR) & ~0x1Fu; a < end; a += 0x20)
				dc_inval(a);
			irq = cpsr_read();
			cpsr_write_c(irq | 0xC0);
			R32(buf + ROB_NEXT) = R32(RO_BUF_FREE);
			R32(RO_BUF_FREE) = buf;
			cpsr_write_c(irq);
		}
	}
	R8(q + ROF_SPECIAL) = 0;
	f = R32(q + ROF_FRAME);
	R16(f + RXF_BYTES) = R16(f + RXF_BYTES) + 0x8000;
	next = R32(RO_FRAME_FREE);
	R32(q + ROF_NEXT) = next;
	R32(RO_FRAME_FREE) = q;
	return next;
}
