/* sta_rows.c - rows and levels of the stations, frames built for them */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

#define LE32(a) (R8((a)) | (R8((a) + 1) << 8) | (R8((a) + 2) << 16) | ((uint32_t)R8((a) + 3) << 24))

/* ------------------------------------------------------------------ 0x35BA0 */
uint32_t os_rate_station_reset(uint32_t n, uint32_t on);

/* stock 0x3CD00, entered only from 0x35BA0: what the host says of the station n changed: s (PEER) goes to its record (it is that place already), ASSOC_HT
 * becomes 4 when it has HT rates, and its rates are worked out again (os_rate_station_reset), for one stream when
 * it saves power with one chain. The stock also returns at once for s = 0, which its only caller never gives. */
static uint32_t sta_apply(uint32_t s, uint32_t n)
{
	const uint32_t d = STA(n);

	if (LE32(s + PEER_HT_RATES) != 0)
		R8(d + ASSOC_HT) = 4;
	os_memcpy((uint8_t *)(uintptr_t)(d + ASSOC_PEER), (const uint8_t *)(uintptr_t)s, PEER_SIZE);
	return os_rate_station_reset(n, (R8(s + PEER_HT_CAPS) & 0xC) != 0);
}

/* stock 0x35BA0 (called through a pointer): an associated station (address at p + 8) changes its width (byte p + 0xE) and its number of streams n (byte p +
 * 0xF), as in an operating mode notification. Its map of VHT rates (PEER_VHT_RATES) follows: with more streams than
 * before, the new ones get the MCS of the first (and the upper half of the map is lost, as in the stock); with fewer, those beyond n get none. Then its rates
 * are worked out again. 0 when there is no such station. */
uint32_t os_sta_width_cmd(const uint8_t *p)
{
	const uint32_t pp = (uint32_t)(uintptr_t)p;
	uint32_t e, s, w, r4 = 1, n, sh, lim;

	e = os_hash_find_exact(1, (const uint16_t *)(uintptr_t)(pp + 8));
	if (e == 0)
		return 0;
	s = STA(R16(e + STN_NUMBER)) + ASSOC_PEER;
	R8(s + PEER_WIDTH) = R8(pp + 0xE);
	w = LE32(s + PEER_VHT_RATES);
	if ((0xC000 & ~w) != 0)
		r4 = 8;
	else if ((0x3000 & ~w) != 0)
		r4 = 7;
	else if ((0xC00 & ~w) != 0)
		r4 = 6;
	else if ((0x300 & ~w) != 0)
		r4 = 5;
	else if ((0xC0 & ~w) != 0)
		r4 = 4;
	else if ((0x30 & ~w) != 0)
		r4 = 3;
	else if ((0xC & ~w) != 0)
		r4 = 2;
	n = R8(pp + 0xF);
	if (n > r4) {
		do {
			w = LE32(s + PEER_VHT_RATES);
			sh = r4 << 1;
			lim = (uint16_t)~(3u << sh);
			w = (w & lim) | (uint16_t)((w & 3) << sh);
			R8(s + PEER_VHT_RATES) = (uint8_t)w;
			R8(s + PEER_VHT_RATES_1) = (uint8_t)(w >> 8);
			R8(s + PEER_VHT_RATES_2) = (uint8_t)(w >> 16);
			R8(s + PEER_VHT_RATES_3) = (uint8_t)(w >> 24);
			r4 = (r4 + 1) & 0xFF;
			n = R8(pp + 0xF);
		} while (n > r4);
	} else if (n < r4) {
		do {
			w = LE32(s + PEER_VHT_RATES);
			w |= 0xC000u >> ((8 - r4) << 1);
			R8(s + PEER_VHT_RATES) = (uint8_t)w;
			R8(s + PEER_VHT_RATES_1) = (uint8_t)(w >> 8);
			R8(s + PEER_VHT_RATES_2) = (uint8_t)(w >> 16);
			R8(s + PEER_VHT_RATES_3) = (uint8_t)(w >> 24);
			r4 = (r4 - 1) & 0xFF;
			n = R8(pp + 0xF);
		} while (n + 1 <= r4);
	}
	return sta_apply(s, R16(e + STN_NUMBER));
}

/* step rates1, not in the stock (host command 0x11F0): the record p + 0xE (PEER, as when the station was declared) says anew what an associated station (address at
 * p + 8) may be sent: its legacy, HT and VHT rates, its HT and VHT capabilities (40 MHz, short guard interval) and its width.  The host leaves out the rates it does
 * not want (iw set bitrates), or follows a station that changes its width; the rest of the record stays.  Its rates are worked out again.  0, and nothing done, when
 * there is no such station or no rate at all. */
uint32_t os_sta_rates_cmd(const uint8_t *p)
{
	const uint32_t want = (uint32_t)(uintptr_t)p + 0xE;
	uint32_t e = os_hash_find_exact(1, (const uint16_t *)(uintptr_t)(p + 8)), s;

	if (e == 0 || (LE32(want + PEER_RATES) == 0 && LE32(want + PEER_HT_RATES) == 0))
		return 0;
	s = STA(R16(e + STN_NUMBER)) + ASSOC_PEER;
	os_memcpy((uint8_t *)(uintptr_t)s, (const uint8_t *)(uintptr_t)want, PEER_CAPS);
	os_memcpy((uint8_t *)(uintptr_t)(s + PEER_HT_CAPS), (const uint8_t *)(uintptr_t)(want + PEER_HT_CAPS), 2);
	os_memcpy((uint8_t *)(uintptr_t)(s + PEER_VHT_RATES), (const uint8_t *)(uintptr_t)(want + PEER_VHT_RATES), PEER_WIDTH + 1 - PEER_VHT_RATES);
	(void)sta_apply(s, R16(e + STN_NUMBER));
	return 1;
}

/* ------------------------------------------------------------------ 0x35D6C */
/* stock 0x35D6C (called through a pointer): what the station (address at p + 8) takes in one A-MPDU sub-frame: STN_AMSDU_SET gets the byte p + 0xE (0:
 * nothing more). For each of its eight priorities chosen by the map p + 0xF, with a size p + 0x10 that is not 0:
 * the bytes of its MPDUs (TXQ_MPDU_BYTES: 1 = 3895, 2 = 7991, 3 = 11454, or 3838, 7935 without VHT, never more than what the station receives) and how many
 * frames may share one (TXQ_AMSDU_MAX: one for each 64 bytes, at most AMSDU_LIMIT). The others:
 * one frame each. Returns 8, or 0. With the reserved value 3 of the capabilities the limit of the priority before holds; on the first one the stock reads a
 * register it never set: no limit here. */
uint32_t os_sta_amsdu_cmd(uint32_t pp)
{
	uint32_t lim = 0x2CBE;
	uint32_t e, b, h, x, sta, i, row, sel, ty, r5, w, sbv, v;

	e = os_hash_find_exact(1, (const uint16_t *)(uintptr_t)(pp + 8));
	if (e == 0)
		return 0;
	b = R8(pp + 0xE);
	R8(e + STN_AMSDU_SET) = (uint8_t)b;
	if (b == 0)
		return b;
	h = R16(e + STN_NUMBER);
	x = R32(AMSDU_LIMIT);
	sta = STA(h) + ASSOC_PEER;
	for (i = 0; i < 8; i++) {
		row = R32(STA_ROWS) + TXQ_SIZE * ((R16(e + STN_NUMBER) << 3) + 0x80 + i);
		sel = R8(pp + 0xF);
		if ((sel & (1u << i)) == 0 || (ty = R8(pp + 0x10)) == 0) {
			R8(row + TXQ_AMSDU_MAX) = 1;
			continue;
		}
		r5 = R32(sta + PEER_VHT_CAPS);
		if (r5 != 0) {
			w = R8(sta + PEER_VHT_CAPS) & 3;
			if (w == 0)
				lim = 0xF37;
			else if (w == 1)
				lim = 0x1F37;
			else if (w == 2)
				lim = 0x2CBE;
			if (ty == 1)
				r5 = 0xF37;
			else if (ty == 2)
				r5 = 0x1F37;
			else if (ty == 3)
				r5 = 0x2CBE;
			else
				r5 = 0xF37;
		} else {
			lim = (R8(sta + PEER_HT_CAPS_1) & 8) ? 0xEFE : 0x1EFF;
			if (ty == 1)
				r5 = 0xEFE;
			else if (ty == 2 || ty == 3)
				r5 = 0x1EFF;
			else
				r5 = 0xEFE;
		}
		if (r5 > lim)
			r5 = lim;
		sbv = r5 > 0x2CBE ? 0x2CBE : r5;
		v = sbv >> 6;
		if (v > x)
			v = x;
		R8(row + TXQ_AMSDU_MAX) = (uint8_t)v;
		R16(row + TXQ_MPDU_BYTES) = (uint16_t)sbv;
	}
	return 8;
}

/* ------------------------------------------------------------------ 0x3577C */
/* stock 0x3577C, the host command that fixes the rates: the rate of the group frames and of the management ones first (os_group_rate_set), then, when the
 * words p + 8 and p + 0xC are both 1, RATE_MODE 3 and RATE_FIXED made from the kind a (p + 0x14) and the
 * rate b (p + 0x1C): 4 = b is a rate word; 2 = VHT, 1 = HT, at the width of the channel, with the short guard interval if RATE_GUARD is 2; any other = a
 * legacy rate in units of 500 kbit/s. All four chains. Returns what the stock leaves in r0. */
uint32_t os_fixed_rate_cmd(const uint8_t *p)
{
	const uint32_t pp = (uint32_t)(uintptr_t)p;
	uint32_t a, b, w, t, m, c;
	uint32_t buf[4];
	uint8_t out = 0;

	a = LE32(pp + 0x14);
	b = LE32(pp + 0x1C);
	os_memset_std((uint8_t *)buf, 0, 8);
	os_group_rate_set(p);
	if (LE32(pp + 8) != 1)
		return R8(pp + 0xB);
	w = LE32(pp + 0xC);
	if (w != 1)
		return w;
	R32(RATE_MODE) = 3;
	if (a == 4) {
		R32(RATE_FIXED) = b;
		return RATE_FIXED;
	}
	if (a == 2) {
		w = buf[0];
		t = R32(CUR_WIDTH);
		m = t & 0xFF;
		w = ((w & ~3u) + 2) & ~4u;
		if (m == 4)
			m = 2;
		w = (w & ~0x30u) | ((m & 3) << 4);
		buf[0] = w;
		w = R32(RATE_GUARD) == 2 ? w | 0x40 : w & ~0x40u;
		w = (w & ~0x7F00u) | ((b & 0x7F) << 8);
		w &= ~0x8000u;
		buf[0] = w;
		c = os_req_code_kind2(b & 0xF, t, (b >> 4) & 3);
		w = buf[0];
		w = (w & ~0x3F0000u) | ((c & 0x3F) << 16);
		w = (w & ~0x800000u) | 0x400000;
		buf[0] = w;
	} else if (a == 1) {
		m = R8(CUR_WIDTH);
		w = (buf[0] & ~3u) + 1;
		if (m > 1)
			m = 1;
		w &= ~4u;
		w = (w & ~0x30u) | ((m & 3) << 4);
		buf[0] = w;
		w = buf[0];
		w = R32(RATE_GUARD) == 2 ? w | 0x40 : w & ~0x40u;
		w = (w & ~0x7F00u) | ((b & 0x7F) << 8);
		w &= ~0x8000u;
		buf[0] = w;
		c = os_req_code_kind1(b & 3, m);
		w = buf[0];
		w = (w & ~0x3F0000u) | ((c & 0x3F) << 16);
		w &= ~0xC00000u;
		buf[0] = w;
	} else {
		os_legacy_rate_number(b & 0xFF, &out);
		w = buf[0] & ~0x77u;
		w = (w & ~0x7F00u) | ((out & 0x7F) << 8);
		buf[0] = w;
		w = (w & ~0x8000u) | ((R8(PREAMBLE_SHORT) & 1) << 15);
		w &= ~0xFF0000u;
		buf[0] = w;
	}
	((volatile uint8_t *)buf)[3] = 0xF;
	os_memcpy((uint8_t *)RATE_FIXED, (const uint8_t *)buf, 4);
	return RATE_FIXED + 3;
}

/* ---- the station frame builder 0xD4804FB8 (a table callback) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD480BA50, 16 B: header bytes, the first 8 copied */
const uint8_t hdr_d480ba50[16] NAMED(0xD480BA50) = {
	0xAA, 0xAA, 0x03, 0x00, 0x40, 0x96, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};


/* The entries of the table REPORT_STATIONS from index r7, 14 bytes each, appended to the frame while the length stays within 0x100; each copied entry
 * takes one count of S + 4.  Returns the new index; *sbp the new write pointer. */
static uint32_t put_entries(uint32_t a, uint32_t *sbp, uint32_t r7)
{
	uint32_t sb = *sbp, cnt = R32(MEASURE_FOUND);

	if (cnt == 0)
		return r7;
	for (;;) {
		if (R16(a + MRF_BYTES) + HST_SIZE > 0x100)
			break;
		while (R8(REPORT_STATIONS + HST_SIZE * r7 + HST_FRAMES) == 0 && r7 < 0x100)
			r7++;
		os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)(REPORT_STATIONS + HST_SIZE * r7), HST_SIZE);
		R16(a + MRF_BYTES) = R16(a + MRF_BYTES) + HST_SIZE;
		sb += HST_SIZE;
		if (r7 < 0x100)
			r7++;
		cnt = R32(MEASURE_FOUND) - 1;
		R32(MEASURE_FOUND) = cnt;
		if (cnt == 0)
			break;
	}
	*sbp = sb;
	return r7;
}

/* stock 0xD4804FB8 (a = MRF; called through the table 0x56328): the next part of the report of the measures asked in MEASURE_WANTED; its result is not used.
 * Nothing (MRF_STATE 0) before MEASURE_TIME is over. Then the head: REPORT_HEADER and an element of 0x12 bytes with our address, followed by an element for each measure:
 * 1 = the load, 100 less the share of the busy time in %; 2 = the levels, 8 bytes of MEASURE_LEVELS; 4 = the stations heard, once REG_RX_CTRL is put back and the ring
 * read.
 * When they do not fit in one part, bit 15 of MEASURE_WANTED stays set: the next call goes on with them alone. */
void os_measure_report(uint32_t a)
{
	uint32_t r5, r7 = 0, sb = a + MRF_DATA, r8, sl, t, x, v, k, fp;
	uint8_t loc[0x12];

	r5 = R32(MEASURE_WANTED);
	if (r5 != 0 && !(r5 & 0x8000)) {
		t = R32(CLOCK_US) - R32(MEASURE_AT);
		if (t <= R32(MEASURE_TIME)) {
			R16(a + MRF_BYTES) = 0;
			R16(a + MRF_STATE) = 0;
			return;
		}
		R32(MEASURE_WANTED) = 0;
		R32(R32(MEASURE_RING) + RNG_COUNT) = 0;
	}
	if (r5 & 0x8000) {
		R16(a + MRF_BYTES) = 4;
		R16(a + MRF_STATE) = 1;
		r7 = R16(MEASURE_NEXT);
		r7 = put_entries(a, &sb, r7);
		R16(MEASURE_NEXT) = r7;
		if (R32(MEASURE_FOUND) == 0) {
			R16(a + MRF_STATE) = 2;
			r5 &= ~0x8000u;
		}
		R32(MEASURE_WANTED) = r5;
		return;
	}
	os_memset_std(loc, 0, 0x12);
	os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)REPORT_HEADER, 8);
	R16(a + MRF_BYTES) = 0xC;
	t = R16(MEASURE_NUMBER);
	r8 = sb + 8;
	loc[2] = 0x32;
	loc[3] = 0x81;
	os_copy6((const uint8_t *)(uintptr_t)CFG_ADDR, loc + 0xA);
	loc[0x10] = t & 0xFF;
	loc[0x11] = t >> 8;
	loc[0] = 0x12;
	loc[1] = 0;
	os_memcpy((uint8_t *)(uintptr_t)r8, loc, 0x12);
	R16(a + MRF_STATE) = 2;
	sb = r8 + 0x12;
	R16(a + MRF_BYTES) = R16(a + MRF_BYTES) + 0x12;
	sl = 0x12;
	if (r5 & 1) {
		R16(MEASURE_ELEMENT_1) = 9;
		os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)SNAP_ZONE, 2);
		sb += 2;
		os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)MEASURE_ELEMENT_1, 10);
		sb += 10;
		sl = R32(CLOCK_US) - R32(MEASURE_START);
		t = os_cpsr_mask_d4(0x80);
		R32(TIME_BUSY_TOTAL) = (R32(REG_TIME_BUSY) & 0x7FFFFFFFu) + R32(TIME_BUSY_TOTAL);
		os_cpsr_mask_d4(t);
		x = R32(TIME_BUSY_TOTAL) - R32(MEASURE_START_BUSY);
		if (x > sl)
			v = 0x64;
		else
			v = 0x64 - ROM_UDIV(x * 0x64, sl);
		R8(sb) = v;
		sb++;
		r5 &= ~1u;
		R16(a + MRF_BYTES) = R16(a + MRF_BYTES) + 0xD;
		sl = 0x1F;
		R16(r8) = sl;
	}
	if (r5 & 2) {
		R16(MEASURE_ELEMENT_2) = 0x10;
		os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)SNAP_ZONE, 2);
		sb += 2;
		os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)MEASURE_ELEMENT_2, 10);
		for (k = 0; k < 4; k++) {
			R8(sb + 0xA + 2 * k) = R8(MEASURE_LEVELS + 4 * k + 2);
			R8(sb + 0xB + 2 * k) = R8(MEASURE_LEVELS + 4 * k + 4);
		}
		R16(a + MRF_BYTES) = R16(a + MRF_BYTES) + 0x14;
		sl += 0x14;
		sb += 0xA + 8;
		r5 &= ~2u;
		R16(r8) = sl;
	}
	if (r5 & 4) {
		if (R8(REG_RX_CTRL) & 8)
			R32(REG_RX_CTRL) = 0xC0221B6E;
		r5 &= ~4u;
		t = R32(MEASURE_RING);
		if (R32(t + RNG_WRITE) != R32(t + RNG_READ)) {
			TX2(ROM_MUTEX_GET)(MEASURE_MUTEX, 0xFFFFFFFF);
			os_stations_heard();
			TX1(ROM_MUTEX_PUT)(MEASURE_MUTEX);
		}
		x = R32(MEASURE_FOUND);
		if (x != 0) {
			fp = 0xA + HST_SIZE * x;
			R16(MEASURE_ELEMENT_3) = fp - 2;
			os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)SNAP_ZONE, 2);
			sb += 2;
			os_memcpy((uint8_t *)(uintptr_t)sb, (const uint8_t *)(uintptr_t)MEASURE_ELEMENT_3, 10);
			sb += 10;
			R16(a + MRF_BYTES) = R16(a + MRF_BYTES) + 0xC;
			R16(r8) = sl + fp + 2;
			R16(MEASURE_NEXT) = r7;
			r7 = put_entries(a, &sb, r7);
			R16(MEASURE_NEXT) = r7;
			if (R32(MEASURE_FOUND) != 0) {
				R16(a + MRF_STATE) = 1;
				r5 |= 0x8000;
			}
		}
	}
	R32(MEASURE_WANTED) = r5;
}

/* ---- of the newdp_dma_process task 0x220B8, 0x2F9A0 (a station's queue level x: its per-access-class pending count follows x, and the station or
 * its parent goes on the ready lists), 0x43908 (the block limit of a slot of STA_RECORDS) and 0x3DA70 (the end of a pending channel switch) */

uint32_t os_rate_entry(uint32_t x);
uint32_t os_queues_limit(uint32_t p, uint32_t q, uint32_t f, uint32_t v);
uint32_t os_radio_channel_set(uint32_t chan, uint32_t mode, uint32_t ref);
uint32_t os_channel_word(void);
uint32_t os_rx_stamp_set(uint32_t a, uint32_t b);
uint32_t os_queues_enabled_set(uint32_t a);
uint32_t os_visit_answer(uint32_t a, uint32_t b);
uint32_t os_beacons_release(void);

/* the tail of 0x2F9A0: s, of count byte +0x8D below x and link +0x70 = 1, is appended to the list k = *(s + 0x84) (head +8,
 * tail +0xC); an empty list adds its bit (half k + 0x10) to the ready mask */
static inline void sta_append(uint32_t s, int32_t x)
{
	uint32_t k;

	if ((int32_t)R8(s + TXQ_SCHEDULED) >= x || R32(s + TXQ_READY_NEXT) != 1)
		return;
	k = R32(s + TXQ_READY_LIST);
	R32(s + TXQ_READY_NEXT) = 0;
	if (R32(k + RLIST_FIRST) == 0) {
		R32(k + RLIST_FIRST) = s;
		R16(QUEUES_READY) = R16(k + RLIST_BIT) | R16(QUEUES_READY);
	} else
		R32(R32(k + RLIST_LAST) + TXQ_READY_NEXT) = s;
	R32(k + RLIST_LAST) = s;
}

/* stock 0x2F9A0 (s, x): flag 8 of byte s + 0x93 set: byte s + 0x8C = x, then the tail.  Else the byte p + 0x108 + (flag 4) of the
 * parent p = *(s + 0x2C) gains x - byte s + 0x8C, s + 0x8C = x.  A parent with byte +0x10E set is linked into (count byte
 * p + 0x108 + (p + 0x100 == 0) nonzero, link p + 0xF0 = 1) or out of (that byte zero, link not 1) the list m = *(p + 0x50)
 * (head +0x20, tail +0x24; links p + 0xF0 next... p + 0xF4).  Else, s + 0x3B not 1, the entry e = *(p + 0xF8) with a station
 * q = *(e + 0x30) gets byte e + 0x35 = 1; q with byte +0x10 zero, either e + 0x28 (then e + 0x28 = q + 0x70) or of link 1, is
 * pushed on the head of its list; then the tail. */
void os_sta_level_set(uint32_t s, uint32_t x)
{
	uint32_t b = R8(s + TXQ_MODE), p, q, c, m, t, e, k, by_mode;

	if (b & 8) {
		R8(s + TXQ_LEVEL) = x;
		sta_append(s, (int32_t)x);
		return;
	}
	p = R32(s + TXQ_STA);
	by_mode = p + ((b >> 2) & 1);
	R8(by_mode + STN_POLL_LEVEL) = x - R8(s + TXQ_LEVEL) + R8(by_mode + STN_POLL_LEVEL);
	R8(s + TXQ_LEVEL) = x;
	if (R8(p + STN_SLEEP) != 0) {
		t = R32(p + STN_POLL_QUEUES);
		c = R32(p + STN_HELD_NEXT);
		m = R32(p + STN_BSS);
		if (R8(p + (t == 0) + 0x108) == 0) {
			if (c == 1)
				return;
			t = R32(p + STN_HELD_PREV);
			if (c == 0)
				R32(m + BSS_HELD_LAST) = t;
			else
				R32(c + STN_HELD_PREV) = t;
			if (t != 0)
				R32(t + STN_HELD_NEXT) = c;
			else
				R32(m + BSS_HELD_FIRST) = c;
			R32(p + STN_HELD_NEXT) = 1;
			return;
		}
		if (c != 1)
			return;
		t = R32(m + BSS_HELD_LAST);
		R32(p + STN_HELD_PREV) = t;
		R32(p + STN_HELD_NEXT) = 0;
		if (t != 0)
			R32(t + STN_HELD_NEXT) = p;
		else
			R32(m + BSS_HELD_FIRST) = p;
		R32(m + BSS_HELD_LAST) = p;
		return;
	}
	if (R8(s + TXQ_AMPDU_MAX) != 1 && (e = R32(p + STN_GROUP)) != 0 && (q = R32(e + MUG_CURRENT)) != 0) {
		R8(e + MUG_CHANGED) = 1;
		if (R8(q + TXQ_REAP) == 0) {
			if (R32(e + MUG_FIRST) == q)
				R32(e + MUG_FIRST) = R32(q + TXQ_READY_NEXT);
			else if (R32(q + TXQ_READY_NEXT) != 1)
				goto tail;
			k = R32(q + TXQ_READY_LIST);
			R32(q + TXQ_READY_NEXT) = R32(k + RLIST_FIRST);
			if (R32(k + RLIST_FIRST) == 0) {
				R32(k + RLIST_LAST) = q;
				R16(QUEUES_READY) = R16(k + RLIST_BIT) | R16(QUEUES_READY);
			}
			R32(k + RLIST_FIRST) = q;
		}
	}
tail:
	sta_append(s, (int32_t)x);
}

/* stock 0x43908 (station a, k, rate word c): the rate c bounds the MPDUs of its queues (os_queues_limit; k = 1 those of its MU group); without a steering
 * matrix the beamforming bit goes. Returns 1, or 0 when the station is not there. */
uint32_t os_queues_limit_rate(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t w = STA(a), p;

	if (R8(w + ASSOC_STATE) != 8)
		return 0;
	p = R32(w + ASSOC_STA);
	if (R8(p + STN_STEERING) == 0xFF)
		c &= ~0x800000u;
	os_queues_limit(p, os_rate_entry(c), b, 0xFF);
	return 1;
}

/* stock 0x3DA70: the visit is given up, because the transmitter starts again: the same end as os_visit_end, with VIS_STEP 0 for the host; then the
 * mutex of the channel is given back.
 * Returns what the stock left in r0. */
uint32_t os_visit_give_up(void)
{
	uint32_t rings, write, read, req;

	R8(R32(OFFCHAN_REQUEST) + VIS_STEP) = 0;
	if (R8(OFFCHAN_BUSY) == 0)
		return 0;
	rings = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
	write = R32(rings);
	read = R32(rings + 4);
	if (write + 1 == read || (write == 0x7F && read == 0))
		return write;
	if (os_radio_channel_set(R16(CFG_CHANNEL_WANTED), R8(CFG_WIDTH_WANTED), 0) == 0)
		return 0;
	os_rx_stamp_set(os_channel_word(), QUOTAS_ASKED);
	R8(OFFCHAN_QUEUES_HELD) = 0;
	os_queues_enabled_set(0x7F);
	req = R32(OFFCHAN_REQUEST);
	os_visit_answer(R32(req + VIS_TAG), R8(req + VIS_STEP));
	os_beacons_release();
	R32(OFFCHAN_ENDED) = 1;
	R8(OFFCHAN_BUSY) = 0;
	return TX1(ROM_MUTEX_PUT)(CHANNEL_MUTEX);
}

