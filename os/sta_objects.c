/* sta_objects.c - what is computed for a station: rate codes and records, air time of a frame, keys of its group, counters */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "rate_record.h"

/* ------------------------------------------------------------------ 0x27A0 */
/* stock 0x27A0: copy the six bytes at a to b, and again to b + 6.  The stock returns what its
 * unrolled copy leaves in r0 (the address of the last byte written, b + 11). */
uint32_t os_mac_dup(const uint8_t *a, uint8_t *b)
{
	os_memcpy(b, a, 6);
	os_memcpy(b + 6, a, 6);
	return (uint32_t)(uintptr_t)b + 11;
}

/* ------------------------------------------------------------------ 0x3808 */
/* stock 0x3808: how long a frame of n bytes lasts at the rate word (RTE_WORD), us. */
uint32_t os_frame_time(uint32_t n, uint32_t word)
{
	uint32_t c = (word >> 6) & 1, s, t;

	if (word & 1)
		return os_ht_time(n, ((word & 0x10) ? 0x80u : 0u) | ((word >> 8) & 0x1F), c);
	if (word & 2) {
		uint32_t x = (word >> 4) & 3, y = (word >> 12) & 3;

		return os_vht_time(n, ((word >> 8) & 0xF) + 30 * x + 10 * y, c, (int32_t)y);
	}
	s = (word >> 8) & 0xF;
	t = R8(LEGACY_RATES + s);
	if (s > 3) {
		uint32_t q = ROM_UDIV((t << 1) + (n << 3) + 0x15, t << 1);

		return 0x14 + (q << 2) + R8(CFG_SIGNAL_US);
	} else {
		uint32_t q = ROM_UDIV(t + (n << 4) - 1, t);

		return q + ((word >> 15) & 1 ? 0x60 : 0xC0);
	}
}

/* ------------------------------------------------------------------ 0x28F54, 0x290C8 */
/* stock 0x290C8: look up the record of the key *key (type 1) and return the halfword >> 4 at +0x38 of
 * the cell of the table *(STA_ROWS) selected by 8 * index (+0x18) + 0x80 + b (8352 bytes each); 0 when the
 * key is unknown. */
uint32_t os_hash_val(const uint16_t *key, uint32_t b)
{
	uint32_t e = os_hash_find_masked(1, key);
	uint32_t x;

	if (e == 0)
		return 0;
	x = ((uint32_t)R16(e + STN_NUMBER) << 3) + 0x80 + b;
	x *= 261;
	x = R32(STA_ROWS) + (x << 5);
	return R16(x + TXQ_SEQ) >> 4;
}

/* stock 0x28F54: bind the value b to the key *a at the slot c (0..0x10): unless the key is the
 * current own key (slot 0x10), a slot with the same key gets its cell filled in place, otherwise the
 * hash record of the key (type 1) is pointed at a fresh cell.  Returns the cell / record. */
uint32_t os_key_group_bind(const uint16_t *a, uint32_t b, uint32_t c)
{
	const uint32_t g = DP_STATE;
	uint32_t k2 = R16((uintptr_t)a + 4);
	uint32_t ent = R32(BSS_TABLE) + (c << 6);
	uint32_t q, x, e, h, key;

	if (c == 0x10) {
		uint32_t m = R16(OWN_ADDR_2) & R16(g);

		if (m == (R16(g) & k2) && R16(OWN_ADDR_1) == R16((uintptr_t)a + 2) &&
		    (R16(OWN_ADDR) & ~2u) == (R16((uintptr_t)a) & ~2u))
			return (uint32_t)(uintptr_t)a;
	}
	if (k2 == R16(ent + BSS_ADDR_2) && R16((uintptr_t)a + 2) == R16(ent + BSS_ADDR_1) && R16((uintptr_t)a) == R16(ent + BSS_ADDR)) {
		q = R32(STA_ROWS);
		x = R32(KEY_TABLE) + (c << 7);
		q = R32(q + ((c * 261) << 8) + 0x2C);
		R32(q + STN_TX_KEYS + 4) = x;
		R8(x + KEYR_CIPHER) = (uint8_t)b;
		x = R32(q + STN_TX_KEYS + 4);
		R16(x + KEYR_PN_LOW) = 0;
		R32(x + KEYR_PN_HIGH) = 0;
		R32(q + STN_TX_KEYS + 8) = R32(q + STN_TX_KEYS + 4);
		return q;
	}
	e = os_hash_find_masked(1, a);
	if (e == 0)
		return 0;
	h = R16(e + STN_NUMBER);
	if (h == 0)
		return e;
	R8(e + STN_KEY) = 0xFF;
	x = 0x860 + (h << 5) + R32(KEY_TABLE);
	R32(e + STN_TX_KEYS) = x;
	R8(x + KEYR_CIPHER) = (uint8_t)b;
	key = R32(e + STN_TX_KEYS);
	R16(key + KEYR_PN_LOW) = 0;
	R32(key + KEYR_PN_HIGH) = 0;
	return key;
}

/* ------------------------------------------------------------------ 0x39EB8 */
/* stock 0x39EB8: in the elements (IE) from `first` on, the three low bits of v (place of the second channel, wider than 20 MHz) go to the element HT
 * operation, and to that of the
 * makers BCN_OUI_HT and BCN_OUI_HT_2 if one of them is behind it. The walk is bounded by the length of the beacon of the interface 0. */
void os_ht_second_patch(uint32_t first, uint32_t v)
{
	uint32_t len = R16(R32(BCN_FRAME_0) + HDR_BYTES);
	uint32_t ht = first, e, from, b;

	if (len == 0)
		return;
	for (;;) {
		if (R8(ht + IE_ID) == 0x3D)
			break;
		ht += 2 + R8(ht + IE_BYTES);
		if (!((int32_t)(ht - first) < (int32_t)len))
			return;
	}
	if (ht == 0)
		return;
	b = (v & 7) | (R8(ht + IE_HT_SECOND) & ~7u);
	R8(ht + IE_HT_SECOND) = (uint8_t)b;
	len = R16(R32(BCN_FRAME_0) + HDR_BYTES);
	if (len == 0)
		return;
	e = ht;
	for (;;) {
		if (R8(e + IE_ID) == 0xDD)
			break;
		e += 2 + R8(e + IE_BYTES);
		if (!((int32_t)(e - ht) < (int32_t)len))
			return;
	}
	if (e == 0)
		return;
	for (;;) {
		if (R8(e + IE_OUI_TYPE) == 0x34) {
			if (os_memcmp_i8((const uint8_t *)(e + IE_OUI), (const uint8_t *)BCN_OUI_HT_2, 3) != 0) {
				if (e != 0)
					R8(e + IE_OUI_HT_SECOND) = (uint8_t)b;
				return;
			}
			if (os_memcmp_i8((const uint8_t *)(e + IE_OUI), (const uint8_t *)BCN_OUI_HT, 3) != 0) {
				if (e != 0)
					R8(e + IE_OUI_HT_SECOND_2) = (uint8_t)b;
				return;
			}
			if (e == 0)
				return;
			R8(e + IE_OUI_HT_SECOND) = (uint8_t)b;
			return;
		}
		e = e + 2 + R8(e + IE_BYTES);
		from = e;
		for (;;) {
			if (R8(e + IE_ID) == 0xDD)
				break;
			e += 2 + R8(e + IE_BYTES);
			if (!((int32_t)(e - from) < (int32_t)len))
				return;
		}
		if (e == 0)
			return;
	}
}

/* ------------------------------------------------------------------ 0x3C8A0 */
/* stock 0x3C8A0: reset the two 3-word areas at STA_LIST_1 / STA_LIST_2 and the 316 per-station records of
 * 108 bytes at STA_RECORDS (byte +0 and +0x66 cleared, halfword +8 = index, word +0x34 cleared).
 * Returns 316. */
uint32_t os_sta_records_init(void)
{
	uint32_t i;

	os_zero3((uint32_t *)STA_LIST_1);
	os_zero3((uint32_t *)STA_LIST_2);
	for (i = 0; i < 0x13C; i++) {
		R8(STA(i)) = 0;
		R16(STA(i) + 8) = (uint16_t)i;
		R32(STA(i) + 0x34) = 0;
		R8(STA(i) + 0x66) = 0;
	}
	return 0x13C;
}

/* ------------------------------------------------------------------ 0x3CB10 */
/* stock 0x3CB10: 1 = the station n takes the short guard interval at the width b (as CUR_WIDTH), or at its own if it is narrower; 0 when the host allows the
 * long one only (RATE_GUARD). The width is asked for again at each test, as in the stock. */
uint32_t os_sta_short_gi(uint32_t n, uint32_t b)
{
	uint32_t lvl = os_sta_width(n);
	uint32_t mode = R32(RATE_GUARD);

	if (mode != 2 && mode != 3)
		return 0;
	if (lvl > b) {
		if (b == 0)
			return (R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) >> 5) & 1;
		if (b == 1)
			return (R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) >> 6) & 1;
		if (b == 4)
			return (R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) >> 5) & 1;
		return (R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) >> 6) & 1;
	}
	if (os_sta_width(n) == 0)
		return (R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) >> 5) & 1;
	if (os_sta_width(n) == 1)
		return (R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) >> 6) & 1;
	if (os_sta_width(n) == 4)
		return (R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) >> 5) & 1;
	return (R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) >> 6) & 1;
}

/* ------------------------------------------------------------------ 0x3A020, 0x3B71C */
/* stock 0x3A020: the place of the second channel and the width bit (v, three bits: IE_HT_SECOND) go to the elements of the interface n, whose beacon is to be
 * made again.
 * Returns what os_irq_mask_a_set gives. */
uint32_t os_ht_second_set(uint32_t n, uint32_t v)
{
	os_ht_second_patch(R32(BCN_ELEMENTS) + BEL_SIZE * n + BEL_HT, v);
	R32(BCN_CHANGED + 4 * n) = BSS_PARAMS(n);
	R32(BCN_HT_SECOND) = v;
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* stock 0x3B71C: the interface n announces a change of channel: `el` has the mode, the channel and the beacons left where the element 0x25 has them, then the
 * width (as CSA_WIDTH),
 * the place of the primary channel and that of the second one. The elements 0x25 and, for 802.11ac, 0xC2 are filled; the beacons count down (os_bss_step).
 * Returns the channel. */
uint32_t os_csa_announce(uint32_t n, const uint8_t *el, uint32_t width, uint32_t primary, uint32_t second)
{
	const uint32_t csa = BCN_CSA, on = CSA_ON;
	uint32_t wide = 0, centre = 0;

	R8(csa + IE_ID) = 0x25;
	R8(csa + IE_CSA_MODE) = R8((uintptr_t)el + IE_CSA_MODE);
	R8(csa + IE_CSA_CHANNEL) = R8((uintptr_t)el + IE_CSA_CHANNEL);
	R8(csa + IE_CSA_LEFT) = R8((uintptr_t)el + IE_CSA_LEFT);
	R8(csa + IE_BYTES) = 3;
	R8(CSA_LEFT + n) = R8((uintptr_t)el + IE_CSA_LEFT);
	R32(on + 4 * n) = 1;
	if (R8(BCN_MODE) - 0x10u <= 0xC) {
		const uint32_t w = BCN_CSA_WIDTH;

		R8(w + IE_ID) = 0xC2;
		R8(w + IE_BYTES) = 3;
		if (width == 4) {
			centre = os_chan_map_code(R8((uintptr_t)el + IE_CSA_CHANNEL), 4) & 0xFF;
		} else if (width == 5) {
			wide = 1;
			centre = os_chan_map_code(R8((uintptr_t)el + IE_CSA_CHANNEL), 5) & 0xFF;
		} else if (width == 6) {
			wide = 2;
			centre = os_chan_map_code(R8((uintptr_t)el + IE_CSA_CHANNEL), 6) & 0xFF;
		}
		R8(w + IE_WIDE_WIDTH) = (uint8_t)wide;
		R8(w + IE_WIDE_CENTRE) = (uint8_t)centre;
		R8(w + IE_WIDE_CENTRE_2) = 0;
	}
	R32(BCN_CHANGED + 4 * n) = BSS_PARAMS(n);
	os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
	R8(CSA_CHANNEL) = R8((uintptr_t)el + IE_CSA_CHANNEL);
	R8(CSA_WIDTH) = (uint8_t)width;
	R8(CSA_PRIMARY_POS) = (uint8_t)primary;
	R8(CSA_SECOND) = (uint8_t)second;
	return R8((uintptr_t)el + IE_CSA_CHANNEL);
}

/* ------------------------------------------------------------------ 0x41E04, 0x40254, 0x36228 */
/* stock 0x41E04: the rate word b enters the table of the record a (RCT), at its place by the data it brings (RATE_GOODPUT_); its number (RCE_NUMBER) is not
 * set. Returns its index, 0xFF when the table is full. */
uint32_t os_rate_enter(uint8_t *a, uint32_t b)
{
	const uint32_t t7 = RATE_GOODPUT_HT, tb = RATE_GOODPUT_LEGACY, t8 = RATE_GOODPUT_VHT;
	uint32_t w = b;
	uint32_t f0 = (b >> 8) & 0x7F, f2 = (b >> 4) & 3, f1 = (b >> 6) & 1, k = b & 3;
	uint32_t key, c, r4, r0, kk, r1, r2, r3;
	uintptr_t q = (uintptr_t)a;

	if (k == 0 && f0 < 0xE)
		key = R32(tb + 4 * f0);
	else if (k == 2)
		key = R32(t8 + 4 * (f1 + 2 * ((f0 & 0xF) + 2 * (5 * (3 * f2 + ((f0 >> 4) & 3))))));
	else
		key = R32(t7 + 8 * f0 + 4 * f2);
	c = R8(q + RCT_LAST);
	if (c == 0x39)
		return 0xFF;
	r4 = c != 0xFF ? (c + 1) & 0xFF : 0;
	os_memcpy(a + RCT_RATES + 8 * r4, (const uint8_t *)&w, 4);
	r0 = r4;
	while (r0 != 0) {
		r2 = RCT_RATE(q, r0);
		r1 = R32(r2 - RCE_SIZE + RCE_WORD);
		if ((r1 & 3) == 1) {
			kk = R32(t7 + 8 * ((r1 >> 8) & 0x7F) + 4 * ((r1 >> 4) & 3));
		} else {
			r3 = (r1 >> 8) & 0x7F;
			if ((r1 & 3) == 2)
				kk = R32(t8 + 4 * (((r1 >> 6) & 1) +
						   2 * ((r3 & 0xF) + 2 * (5 * (3 * ((r1 >> 4) & 3) + ((r3 >> 4) & 3))))));
			else
				kk = R32(tb + 4 * r3);
		}
		if (kk <= key)
			break;
		{
			uint32_t sl = R32(r2 + RCE_WORD), t3 = R32(r2 - RCE_SIZE + RCE_NUMBER), ip = R32(r2 + RCE_NUMBER);

			r0 = (r0 - 1) & 0xFF;
			R32(r2 - RCE_SIZE + RCE_WORD) = sl;
			R32(r2 - RCE_SIZE + RCE_NUMBER) = ip;
			R32(r2 + RCE_WORD) = r1;
			R32(r2 + RCE_NUMBER) = t3;
		}
	}
	R32(q + RCT_LAST) = r4;
	return r0;
}

/* stock 0x40254: the trial of the record p (RCT) starts anew, at the rate that RATE_START_MODE says: the best one, or half, a quarter of the way up, or the
 * slowest; by default by the signal of the station (PEER_SIGNAL): half from 70 (-dBm) on, a quarter from 80 on. Returns 1. */
uint32_t os_rate_trial_restart(uint32_t *p)
{
	uintptr_t q = (uintptr_t)p;
	uint32_t v = R32(q + RCT_STATION), m = R8(RATE_START_MODE), lvl = R8(STA(v) + ASSOC_PEER + PEER_SIGNAL), sh, x;

	if (m == 1) {
		sh = 0;
	} else if (m == 2) {
		sh = 1;
	} else if (m == 3) {
		sh = 2;
	} else {
		sh = 0;
		if (lvl >= 0x50)
			sh = 2;
		else if (lvl >= 0x46)
			sh = 1;
		if (m == 4)
			sh = 0xFF;
	}
	x = sh == 0xFF ? 0 : R32(q + RCT_LAST) >> sh;
	x &= 0xFF;
	R32(q + RCT_TRIAL) = x;
	R32(q + RCT_INDEX) = x;
	os_rate_trial_begin(p, x);
	rate_counts_clear((uint32_t)q);
	R32(q + RCT_CLEARED_64) = 0;
	R32(q + RCT_STATE) = 0;
	R32(q + RCT_VERDICTS) = 0;
	os_memset_std((uint8_t *)q + RCT_RESULTS, 0, 3 * RCS_SIZE);
	return 1;
}

/* stock 0x36228: the host command 0x1199 for the station at a + 8, by the word a + 0xE: 0 = its rate record is emptied, 1 = the rate word a + 0x12 is added
 * to its table and the trial starts anew, any other = nothing. Returns what the stock leaves in r0. */
uint32_t os_rate_record_cmd(const uint8_t *a)
{
	uintptr_t b = (uintptr_t)a;
	uint32_t e = os_hash_find_exact(1, (const uint16_t *)(b + 8));
	uint32_t h, w, rec;

	if (e == 0)
		return 0;
	h = R16(e + STN_NUMBER);
	w = R8(b + 0xE) | (R8(b + 0xF) << 8) | (R8(b + 0x10) << 16) | ((uint32_t)R8(b + 0x11) << 24);
	rec = RCT_OF(h);
	if (w == 0) {
		os_rate_record_clear((uint8_t *)(uintptr_t)rec, h);
		os_memset_std((uint8_t *)(uintptr_t)rec + RCT_RATES, 0, 58 * RCE_SIZE);
		return rec + RCT_RATES + 58 * RCE_SIZE - 1;
	}
	if (w == 1) {
		w = R8(b + 0x12) | (R8(b + 0x13) << 8) | (R8(b + 0x14) << 16) | ((uint32_t)R8(b + 0x15) << 24);
		os_rate_enter((uint8_t *)(uintptr_t)rec, w);
		return os_rate_trial_restart((uint32_t *)(uintptr_t)rec);
	}
	return R32(RATE_RECORDS);
}

/* ------------------------------------------------------------------ 0xD4800214, 0xD4806DBC */
/* stock 0xD4800214 (D48 image): the mailbox command 22, the counters: 0x68 bytes of TRACE_STATE go to p + 4. The clock of the host comes with it, at + 0x50: it is kept
 * with ours, and goes to the trace block when there is one.
 * The noise, at + 0xC, is CFG_NOISE_GIVEN when CFG_NOISE_FIXED is set; when it is 0, NOISE_LAST or else the radio register 0x67 (also at + 0x10), which is returned; else
 * CFG_STATS. */
uint32_t os_cmd_counters(uint8_t *p)
{
	uintptr_t b = (uintptr_t)p;
	uint32_t q = R32(TASK_TRACE), v, w;

	if (q != 0)
		R32(q + 16 * 22 + TRB_HOST_TIME) = R32(q + 16 * 22 + TRB_TIME) - R32(HOST_CMD_AT) + R32(b + 0x50);
	R32(CMD_RECORD_CLOCK) = R32(b + 0x50);
	R32(CMD_RECORD_AT) = R32(CLOCK_US);
	os_memcpy(p + 4, (const uint8_t *)TRACE_STATE, 0x68);
	if (R8(CFG_NOISE_FIXED) != 0) {
		v = R32(CFG_NOISE_GIVEN);
		R32(b + 0xC) = v;
	} else {
		v = R32(b + 0xC);
	}
	if (v == 0) {
		w = R8(NOISE_LAST);
		if (w == 0)
			w = os_bank_read(0x67);
		R32(b + 0x10) = w;
		R32(b + 0xC) = w;
		return w;
	}
	return RADIO_CFG;
}

/* stock 0xD4806DBC (D48 image): *load = the share of the time when the channel is busy, out of 255, and *load2 = the same from another counter of the MAC.
 * Returns the second one before it is
 * cut to a byte. */
uint32_t os_load_measure(uint8_t *load, uint8_t *load2)
{
	uint32_t a = R32(REG_TIME_BUSY), b = R32(REG_TIME_BUSY_2), c = R32(REG_TIME_BUSY_3), d = R32(REG_TIME_ALL);
	uint32_t q;

	R8((uintptr_t)load) = (uint8_t)ROM_UDIV(((a & 0x7FFFFFFF) + b) * 255, d);
	q = ROM_UDIV((c & 0x7FFFFFFF) * 255, d);
	R8((uintptr_t)load2) = (uint8_t)q;
	return q;
}

/* ------------------------------------------------------------------ 0x434C8, 0x3F58C .. 0x35AF4 */
/* stock 0x434C8: the entry (RTE) of the rate word x: its table by its kind, then width, streams, rate, guard interval (long first) and LDPC (without first).
 * HT: MCS 32 and the ones with STBC have their own places; VHT with STBC: one stream only. */
uint32_t os_rate_entry(uint32_t x)
{
	uint32_t k = x & 3, f4 = (x >> 4) & 3, h23 = (x >> 23) & 1;
	uint32_t lo = (~(x >> 22) & 1) | ((~(x >> 6) & 1) << 1), idx, ip;

	if (k == 1) {
		ip = (x >> 8) & 0x3F;
		idx = lo | ((ip + 8 * (3 * (f4 + 2 * h23))) << 2);
		if ((x & 4) && ip < 8)
			idx = (lo | ((ip + (f4 << 3)) << 2)) + 0x180;
		if (f4 == 1 && ip == 0x20)
			idx = lo + 0x1C0;
		return RATES_HT + (idx << 5);
	}
	if (k == 2) {
		uint32_t t0 = f4 + 4 * h23, f12 = (x >> 12) & 3;

		ip = (x >> 8) & 0xF;
		idx = lo | ((ip + 2 * (5 * (3 * t0 + f12))) << 2);
		if ((x & 4) && !(x & 0x3000))
			idx = (lo | ((ip + 2 * (5 * f4)) << 2)) + 0x3C0;
		return RATES_VHT + (idx << 5);
	}
	ip = (x >> 8) & 0xF;
	if (ip >= 5)
		return RATES_LEGACY + ((ip + 8 * (f4 + 4 * h23) - 5) << 5);
	return RATES_LEGACY + ((((~(x >> 15) & 1) | ((ip + 4 * f4) << 1)) + 0x40) << 5);
}

/* stock 0x3F58C: decode the packed request w (bits 0..5 and 3 -> bit 23, bits 8..15, 4 bits / 6 bits
 * of them depending on w & 3), find its slot (os_rate_entry) and return the 6-bit code at bits
 * 16..21 of the slot word; *o1 receives the halfword at CODE_TABLE + 2 * code, *o2 the top byte of the
 * slot word. */
uint32_t os_rate_code(uint32_t w, uint16_t *o1, uint16_t *o2)
{
	uint32_t m = (w >> 8) & 0xFF, r1 = (w & 0x37) | (((w >> 3) & 1) << 23), r0, p, code;

	if ((w & 3) < 2)
		r0 = r1 | ((m & 0x3F) << 8);
	else
		r0 = ((m & 0xF) << 8) | ((m >> 6) << 12) | r1;
	p = os_rate_entry(r0);
	code = (R32(p + RTE_WORD) >> 16) & 0x3F;
	R16((uintptr_t)o1) = R16(CODE_TABLE + 2 * code);
	R16((uintptr_t)o2) = (uint16_t)(R32(p + RTE_WORD) >> 24);
	return code;
}

/* stock 0xEDEC / 0xEDFC / 0xEE38: build the request word (kind 0 / 1 / 2 in the low bits, the field
 * x from bit 8, for kinds 1 and 2 a mode m -> 0 / 0x10 (1) / 0x20 (4) / 0x30 (5) at bits 4..5, for
 * kind 2 the flag c at bit 14) and decode it with the output pointers NULL (as the stock does). */
uint32_t os_req_code_kind0(uint32_t x)
{
	return os_rate_code(x << 8, 0, 0);
}

static uint32_t mode_bits(uint32_t m)
{
	if (m == 1)
		return 0x10;
	if (m == 4)
		return 0x20;
	if (m == 5)
		return 0x30;
	return 0;
}

uint32_t os_req_code_kind1(uint32_t x, uint32_t m)
{
	return os_rate_code(1 | (x << 8) | mode_bits(m), 0, 0);
}

uint32_t os_req_code_kind2(uint32_t x, uint32_t m, uint32_t c)
{
	return os_rate_code(2 | (x << 8) | (c << 14) | mode_bits(m), 0, 0);
}

/* stock 0x35AF4: for the record r (pointer = the four bytes at p + 8) decode the request word at
 * r + 0xC; store the code at r + 0x10 and the two outputs at r + 0x14 / r + 0x18.  Returns r. */
uint32_t os_rate_decode_cmd(const uint8_t *p)
{
	uintptr_t b = (uintptr_t)p;
	uint16_t o1, o2;
	uint32_t r, code;

#define REC (R8(b + 8) | (R8(b + 9) << 8) | (R8(b + 0xA) << 16) | ((uint32_t)R8(b + 0xB) << 24))
	r = REC;
	code = os_rate_code(R32(r + 0xC), &o1, &o2);
	r = REC;
	R32(r + 0x10) = code;
	r = REC;
	R32(r + 0x14) = o1;
	r = REC;
	R32(r + 0x18) = o2;
	return r;
#undef REC
}

/* ------------------------------------------------------------------ 0x38C4, 0x432E0 */
/* stock 0x38C4: two rates that the MAC uses by itself, with the width of the channel in bits 4..5: 0x8000A13C = 12 Mbit/s, 0x8000A87C = the HT MCS 1; and the
 * power numbers of their kinds for the four widths (0x8000B000, 0x8000B004). Returns the last word. */
uint32_t os_mac_rates_set(void)
{
	uint32_t m = R8(CFG_WIDTH_SET), r5, sb = 0x1B, r6 = 0x1C, r4 = 0x1D, c, r0;

	if (m == 7)
		r5 = 0x30;
	else if (m == 6)
		r5 = 0x20;
	else if (m == 1 || m == 2)
		r5 = 0x10;
	else
		r5 = 0;
	r0 = os_rate_entry(0x700);
	R32(MAC_REGS + 0x13C) = r5 | ((R32(r0 + RTE_WORD) >> 24) << 24) | 0x700;
	c = os_req_code_kind0(7) & 0xFF;
	m = R8(CFG_WIDTH_SET);
	if (m == 7) {
	} else if (m == 6) {
		r4 = 0x1C;
	} else if (m == 1 || m == 2) {
		r6 = 0x1B;
		r4 = r6;
	} else {
		sb = c;
		r4 = c;
		r6 = c;
	}
	R32(MAC_REGS + 0x1000) = c | (sb << 8) | (r6 << 16) | (r4 << 24);
	R32(MAC_REGS + 0x138) = 0x11;
	r0 = os_frame_time(0xE, R32(MAC_REGS + 0x13C));
	R16(CFG_ACK_US) = (uint16_t)(R16(AIR_SIFS) + r0);
	r0 = os_rate_entry(0x101);
	R32(MAC_REGS + 0x87C) = r5 | ((R32(r0 + RTE_WORD) >> 24) << 24) | 0x101;
	r4 = os_req_code_kind1(1, 0) & 0xFF;
	r0 = os_req_code_kind1(1, 1) & 0xFF;
	r0 = r4 | (r0 << 8);
	R32(MAC_REGS + 0x1000 + 4) = r0;
	return r0;
}

/* stock 0x432E0 (p = the host command of os_fixed_rate_cmd): the rate of the group frames (+ 0x54, + 0x55 = its kind) goes to GROUP_RATE, the one of the management frames (+
 * 0x56) to MGMT_RATE, each with its entry (RTE) after it.
 * Kind 0: a legacy rate, by its number in RATE_NUMBERS ({rate, number}, up to the rate 0xFF); 1 or 2: HT or VHT, the value is the MCS, with a short guard interval when
 * RATE_GUARD is 2. At 5 GHz a legacy rate is 5 (6 Mbit/s) at least. Returns the last entry. */
uint32_t os_group_rate_set(const uint8_t *p)
{
	const uint32_t tab = RATE_NUMBERS;
	uintptr_t b = (uintptr_t)p;
	uint32_t kind = R8(b + 0x55), val = R8(b + 0x54), r0, r4 = 0, i, r1;

	r0 = R32(GROUP_RATE) & ~3u;
	if (kind != 0) {
		r0 += kind == 1 ? 1 : 2;
		R32(GROUP_RATE) = r0;
		r1 = R32(RATE_GUARD);
		r0 = R32(GROUP_RATE);
		if (r1 == 2)
			r0 |= 0x40;
		else
			r0 &= ~0x40u;
		r0 &= ~0x34u;
		r0 = (r0 & ~0x7F00u) | ((val & 0x7F) << 8);
		R32(GROUP_RATE) = r0;
	} else {
		i = 0;
		if (R8(tab) != 0xFF) {
			for (;;) {
				if (R8(tab + 2 * i) == val) {
					r4 = R8(tab + 2 * i + 1);
					break;
				}
				i++;
				if (R8(tab + 2 * i) == 0xFF)
					break;
			}
		}
		r0 &= ~0x74u;
		R32(GROUP_RATE) = r0;
		r1 = R32(CUR_BAND);
		if (r1 == 0)
			r0 = (r0 & ~0x7F00u) | ((r4 & 0x7F) << 8);
		else
			r0 = (r0 & ~0x7F00u) | (((r4 < 5 ? 5 : r4) & 0x7F) << 8);
		R32(GROUP_RATE) = r0;
	}
	R32(GROUP_RATE + 8) = os_rate_entry(r0);
	i = 0;
	if (R8(tab) != 0xFF) {
		for (;;) {
			if (R8(tab + 2 * i) == R8(b + 0x56)) {
				r4 = R8(tab + 2 * i + 1);
				break;
			}
			i++;
			if (R8(tab + 2 * i) == 0xFF)
				break;
		}
	}
	r0 = R32(MGMT_RATE) & ~0x77u;
	R32(MGMT_RATE) = r0;
	r1 = R32(CUR_BAND);
	if (r1 != 0 && r4 < 5)
		r4 = 5;
	r0 = (r0 & ~0x7F00u) | ((r4 & 0x7F) << 8);
	R32(MGMT_RATE) = r0;
	r0 = os_rate_entry(r0);
	R32(MGMT_RATE + 8) = r0;
	return r0;
}
