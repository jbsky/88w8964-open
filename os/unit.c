/* unit.c - transmit units: set-up, on, off, re-armed */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the unit bitmap packer 0x32D20 */

/* stock 0x32D20: the TIM (tim) of the interface p (BSS), number n: the DTIM count goes down by one (after 0 it starts again from the period), and each
 * station of the list BSS_HELD_FIRST, for which
 * frames are held, has its bit by its association number (STN_AID); the number 0 is the station of the group frames. Only the bytes of the map that are not 0
 * are sent, from an even one on: `used` has
 * a bit for each byte, m one for each word of `used`.
 * The interface's pair of DTIM_WAKE moves on: its second word becomes the first, and the second is the station of the group frames if this TIM announces
 * them, else 0.
 * p = 0: no TIM: the 16 pairs of DTIM_WAKE move on. */
void os_tim_build(uint32_t p, uint32_t tim, uint32_t n)
{
	uint8_t map[0x100];
	uint32_t used[8], e, aid, k, s, m = 0, group = 0, a, b, first, last, cnt, t, v;

	if (p == 0) {
		for (k = 0; k < 16; k++) {
			a = R32(DTIM_WAKE + 8 * k + 4);
			R32(DTIM_WAKE + 8 * k) = a;
			R32(DTIM_WAKE + 8 * k + 4) = 0;
		}
		return;
	}
	os_memset_lib(map, 0xFC, 0);
	for (k = 0; k < 8; k++)
		used[k] = 0;
	for (e = R32(p + BSS_HELD_FIRST); e > 1; e = R32(e + STN_HELD_NEXT)) {
		aid = R16(e + STN_AID);
		if (aid >= 0x7D8)
			continue;
		if (aid == 0) {
			group = 1;
			continue;
		}
		map[aid >> 3] |= 1u << (aid & 7);
		k = aid >> 8;
		s = (aid >> 3) & 0x1F;
		used[k] |= 1u << s;
		m |= 1u << k;
	}
	a = R8(p + BSS_DTIM_COUNT);
	b = R8(p + BSS_DTIM_PERIOD);
	t = (a != 0 && a < b) ? a : b;
	R8(p + BSS_DTIM_COUNT) = t - 1;
	R8(tim + TIM_ID) = 5;
	R8(tim + TIM_COUNT) = R8(p + BSS_DTIM_COUNT);
	R8(tim + TIM_PERIOD) = R8(p + BSS_DTIM_PERIOD);
	if (m == 0) {
		first = 0;
		cnt = 1;
	} else {
		k = __builtin_ctz(m);
		first = k * 32 + __builtin_ctz(used[k]);
		s = 31 - __builtin_clz(m);
		first &= 0xFE;
		last = s * 32 + 31 - __builtin_clz(used[s]);
		cnt = last - first + 1;
	}
	R8(tim + TIM_BYTES) = cnt + 3;
	R8(tim + TIM_CONTROL) = first + group;
	os_memmove_lib((uint8_t *)(uintptr_t)(tim + TIM_MAP), map + first, cnt);
	a = R32(DTIM_WAKE + 8 * n + 4);
	R32(DTIM_WAKE + 8 * n) = a;
	v = (R8(p + BSS_DTIM_COUNT) == 0 && group != 0) ? R32(p + BSS_GROUP_STA) : 0;
	R32(DTIM_WAKE + 8 * n + 4) = v;
}

/* ---- of the newdp_dma_process task 0x220B8, 0x32598 (the request bits of a finished unit set again on the queues of DP + 0x254 and restarted) and
 * 0x30698 (the band step of the credit DP + 0x114 among the 8 bounds of the table *(DP + 0x618), posted as a block 8 and copied to the record *(DP +
 * 0x610)) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x307D0, 16 B: name given by os_tx_quota_step */
const char s_txdesc_wakeup_307d0[16] NAMED(0x307D0) = "txDesc_Wakeup";

void os_req_start(uint32_t r);
uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_acnt_note(uint32_t a, uint32_t b);

#define BAND_MSG 0x307D0u       /* stock string just past 0x30698 */

/* stock 0x32598: the slot u is posted.  When it was the last one posted of its queue, it no longer is.  For each unit that waited for it (the bytes of SLOT_TAG, the first
 * one first): one of a MU transmission (bit 7) counts, and goes on only when it was the last slot awaited; then the unit (bits 4..5) of the hardware queue (bits 0..3) can
 * start, and the hardware queue is asked to. */
void os_slot_posted(uint32_t u)
{
	uint32_t o = R32(u + SLOT_TXQ), w, s, c, q, mu;

	if (R32(o + TXQ_LAST_POST) == u)
		R32(o + TXQ_LAST_POST) = 0;
	w = R32(u + SLOT_TAG);
	if (w == 0)
		return;
	s = cpsr_read();
	R32(u + SLOT_TAG) = 0;
	cpsr_write_c(s | 0xC0);
	do {
		if (w & 0x80) {
			mu = R32(o + TXQ_MU_UNIT);
			c = (R8(mu + MUX_WAITING) - 1) & 0xFF;
			R8(mu + MUX_WAITING) = c;
			if (c != 0)
				goto next;
		}
		q = QUEUE_BLOCKS + ((w & 0xF) << 6);
		R8(q + HWQ_TO_START) |= 1u << (w >> 4 & 3);
		os_req_start(q);
next:
		w >>= 8;
	} while (w != 0);
	cpsr_write_c(s);
}

/* stock 0x30698: the more cells are in use (TX_CELL_COUNT, out of 0x40000; above: the stock stops), the fewer frames each queue may hold. TX_QUOTA_TABLE
 * begins with the free cells at which each of the steps 0 to 7 ends, then has a line of 16 words for each step: the TXL_FRAMES_HIGH of the entries 0 to 15 of
 * TX_LIMITS. The step is chosen, its line copied, and TX_CELL_HIGH and TX_CELL_LOW are the numbers of cells in use at which to come back here, 0x400 further
 * than the bound on the side it came from. The host is told (code 8). Returns the limit of the last entry. */
uint32_t os_tx_quota_step(void)
{
	uint32_t t = R32(TX_QUOTA_TABLE), key, lo = 0, hi = 7, mid, i, c, a, b, d, s, j, x, y;

	if (R32(TX_CELL_COUNT) > 0x40000) {
		os_trace(BAND_MSG, 0);
		STOCK(AT_GIVE_UP, void (*)(void))();
	}
	key = 0x40000 - R32(TX_CELL_COUNT);
	do {
		mid = (uint32_t)((int32_t)(lo + hi) >> 1);
		if (R32(t + (mid << 2)) <= key)
			lo = mid + 1;
		else
			hi = mid;
	} while ((int32_t)lo < (int32_t)hi);
	i = lo;
	if (i == 0)
		a = 0x40000;
	else {
		c = R32(TX_QUOTA_STEP);
		a = R32(t + (i << 2) - 4) - 1;
		if (c < i)
			a -= 0x400;
		a = a >= 0x40000 ? 0x40000 : 0x40000 - a;
	}
	R32(TX_CELL_HIGH) = a;
	if (i == 7)
		b = 0;
	else {
		c = R32(TX_QUOTA_STEP);
		b = R32(t + (i << 2));
		if (i < c && c < 8)
			b += 0x400;
		b = b < 0x40000 ? 0x40000 - b : 0;
	}
	R32(TX_CELL_LOW) = b;
	os_acnt_note(8, ((R32(TX_QUOTA_STEP) >= 8 ? 0x80 : 0) | i) & 0xFF);
	R32(TX_QUOTA_STEP) = i;
	d = R32(TX_LIMITS);
	s = t + (i << 6) + 0x1C;
	R32(d + TXL_FRAMES_HIGH) = R32(s);
	for (j = 0; j < 7; j++) {
		x = R32(s + 8 * j + 4);
		y = R32(s + 8 * j + 8);
		R32(TXL_ENTRY(d + TXL_SIZE + TXL_FRAMES_HIGH, 2 * j)) = x;
		(void)R32(s + 8 * j + 12);
		R32(TXL_ENTRY(d + 2 * TXL_SIZE + TXL_FRAMES_HIGH, 2 * j)) = y;
	}
	x = R32(s + 0x3C);
	R32(TXL_ENTRY(d, 15) + TXL_FRAMES_HIGH) = x;
	return x;
}

/* ---- the unit set-up 0x28BB8 */

/* stock 0x28BB8: the MU group idx (MUG) is made of the stations arr (three numbers, 0 = the end), v = its number; flag = 0: it is undone. Each station gets
 * its number of streams, the number and the size of its group, and its rates in it (os_mu_rates_plan). Returns 1 when the group is tied to its queues
 * (os_mu_unit_bind), or undone. (x unused; the stock saves and restores r12.) */
uint32_t os_mu_group_set(uint32_t x, const uint16_t *arr, uint32_t idx, uint32_t v, uint32_t flag)
{
	uint32_t grp = MU_GROUPS + MUG_SIZE * idx, a = (uint32_t)(uintptr_t)arr, r4 = 0, i, h, q, rec, w, c, t, o;

	(void)x;
	if (flag == 0) {
		os_mu_group_mark((const uint32_t *)(uintptr_t)grp, 0);
		os_mu_unit_free((uint8_t *)(uintptr_t)grp);
		return 1;
	}
	R8(grp + MUG_ID) = v;
	R32(grp + MUG_LOAD_MAX) = R32(GROUP_LOAD_START);
	R8(grp + MUG_NEW_RATE) = 0;
	R8(TX_PAIR) = 1;
	for (i = 0; i < 3; i++) {
		h = R16(a + 2 * i);
		if (h == 0)
			break;
		q = R32(STA_NODES) + 0x1E00 + 480 * h;
		r4 = (r4 + 1) & 0xFF;
		R32(grp + MUG_STATIONS + 4 * i) = q;
		rec = STA(R16(a + 2 * i));
		R32(GROUP_WIDTH) = R8(rec + ASSOC_PEER + PEER_WIDTH);
		rec = STA(R16(a + 2 * i));
		w = R8(rec + ASSOC_PEER + PEER_VHT_RATES) | (R32(rec + ASSOC_PEER + PEER_VHT_RATES_1) << 8);
		R32(GROUP_MCS_MAP) = w;
		if ((0xC000u & ~w) != 0)
			c = 8;
		else if ((0x3000u & ~w) != 0)
			c = 7;
		else if ((0xC00u & ~w) != 0)
			c = 6;
		else if ((0x300u & ~w) != 0)
			c = 5;
		else if ((0xC0u & ~w) != 0)
			c = 4;
		else if ((0x30u & ~w) != 0)
			c = 3;
		else if ((0xCu & ~w) != 0)
			c = 2;
		else
			c = 1;
		R32(GROUP_STREAMS) = c;
		R8(q + STN_STREAMS) = R8(GROUP_STREAMS);
		R32(grp + MUG_RATES + 4 * i) = R32(q + STN_MU_RATE);
	}
	for (i = 0; i < 3; i++) {
		h = R16(a + 2 * i);
		if (h == 0)
			break;
		q = R32(STA_NODES) + 0x1E00 + 480 * h;
		R8(q + STN_GROUP_COUNT) = r4;
		R8(q + STN_GROUP_ID) = v;
		t = R16(q + STN_NUMBER);
		o = RCT_OF(t);
		R8(o + RCT_SIZE + RCT_MEMBERS) = r4;
		w = os_tx_chains();
		if (w == 0xF)
			w = 7;
		w = os_popcount(w);
		os_mu_rates_plan(o + RCT_SIZE, (uint16_t)w, r4 == 3 ? 1 : 0);
	}
	os_mu_group_mark((const uint32_t *)(uintptr_t)grp, 1);
	return os_mu_unit_bind(grp) != 0 ? 0 : 1;
}

/* ------------------------------------------------------------------ 0xD4809754 */
/* stock 0xD4809754: the settings of the groups: LINK_LEAK_MAX = a %, MU_AGE_MAX = b, and the period of MU_TIMER from c, in milliseconds, unless it is 0. Returns
 * the result of ThreadX for the mutex. */
uint32_t os_mu_settings(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t r, x;
	int32_t v;

	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 5);
	if (r != 0)
		return r;
	R8(MU_AGE_MAX) = (uint8_t)b;
	os_mu_leak_max_set(a);
	if (c != 0) {
		ROM_TX(ROM_TIMER_INFO, uint32_t (*)(uint32_t, uint32_t, uint32_t *, uint32_t, uint32_t, uint32_t))(MU_TIMER, 0, &x, 0, 0, 0);
		if (x != 0)
			TX1(ROM_TIMER_DEACTIVATE)(MU_TIMER);
		v = (int32_t)(c * 0x10CCC8) / 0x100000;
		ROM_TX(ROM_TIMER_CHANGE, uint32_t (*)(uint32_t, uint32_t, uint32_t))(MU_TIMER, v, v);
		if (x != 0)
			TX1(ROM_TIMER_ACTIVATE)(MU_TIMER);
	}
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}

/* ------------------------------------------------------------------ 0xD48098CC */
/* stock 0xD48098CC: the report (MRP) goes to the host when it is new and the host gave a place for it: with its stations, and one pair more than those of the
 * first n - 2 stations, limited to MU_HOST_REPORT_BYTES. It takes one copy for each 0xFFFF bytes; the last one runs 0xD480987C, which gives the mutex back.
 * Without room for all of them in the ring, MU_REPORTS_LOST counts it. Returns the result of the last copy. */
uint32_t os_mu_report_send(void)
{
	uint32_t r, n, m = MRP_PAIRS, lim, d, s, c, q, t;

	if (R8(MU_REPORT_NEW) == 0 || R32(MU_HOST_REPORT) == 0)
		return 0;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 0);
	if (r != 0)
		return r;
	R8(MU_REPORT_NEW) = 0;
	s = R32(MU_HOST_REPORT);
	d = R32(MU_REPORT_BUF);
	n = (R8(d + MRP_STATION_COUNT + 1) << 8) | R8(d + MRP_STATION_COUNT);
	if (n > 1) {
		t = (601 - n) * (n - 2);
		t += t >> 31;
		m = MRL_SIZE * ((uint32_t)((int32_t)t >> 1)) + MRP_PAIRS + MRL_SIZE;
	}
	lim = R32(MU_HOST_REPORT_BYTES);
	if (lim < m)
		m = lim;
	q = (uint32_t)(((uint64_t)0x80008001u * (m + 0xFFFE)) >> 47);
	if (q > R32(PUSH_ROOM)) {
		R32(MU_REPORTS_LOST) = R32(MU_REPORTS_LOST) + 1;
		return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
	}
	R8(d + MRP_BYTES) = (uint8_t)m;
	R8(d + MRP_BYTES + 1) = (uint8_t)(m >> 8);
	R8(d + MRP_BYTES + 2) = (uint8_t)(m >> 16);
	R8(d + MRP_BYTES + 3) = (uint8_t)(m >> 24);
	R8(d + MRP_CLEARED_4) = 0;
	R8(d + MRP_CLEARED_4 + 1) = 0;
	R8(d + MRP_CLEARED_4 + 2) = 0;
	R8(d + MRP_CLEARED_4 + 3) = 0;
	if (m == 0)
		return 0;
	r = q;
	do {
		c = m >= 0x10000 ? 0xFFFF : m;
		r = os_desc_post(d, s, c, m < 0x10000 ? AT_MU_REPORT_SENT : 0, 0);
		m -= c;
		d += c;
		s += c;
	} while (m != 0);
	return r;
}

/* ------------------------------------------------------------------ 0xD48094D0 */
/* stock 0xD48094D0: the station p will be measured (SND) and enters the report (MRS), 300 at most. Not one with three streams or more, nor one that is
 * already there. Returns the result of ThreadX for the mutex. */
uint32_t os_mu_station_add(uint32_t p)
{
	uint32_t s = p + STN_SOUNDING, b, r, d, n, e, v;

	b = (R16(R32(p + STN_RATE) + RTE_CODE) >> 8) & 3;
	if (b + 1 >= 3)
		return b;
	r = R32(s + SND_NEXT);
	if (r != 0)
		return r;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 5);
	if (r != 0)
		return r;
	if (R32(MU_NODE_COUNT) >= 300)
		return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
	os_list_add((uint32_t *)MU_STATE, (uint32_t *)(uintptr_t)s);
	R32(s + SND_PENDING_NEXT) = 0;
	R16(s + SND_INDEX) = 0xFFFF;
	R32(s + SND_PASS) = 0;
	R16(s + SND_AGE) = 0xFF;
	R16(s + SND_STREAMS) = (uint16_t)(b + 1);
	R8(s + SND_BSS) = R8(R32(p + STN_BSS) + BSS_NUMBER);
	R32(s + SND_REPORT) = 0;
	R8(s + SND_GROUP) = 0xFF;
	d = R32(MU_REPORT_BUF);
	n = (R8(d + MRP_STATION_COUNT + 1) << 8) | R8(d + MRP_STATION_COUNT);
	R8(d + MRP_STATION_COUNT) = (uint8_t)(n + 1);
	R8(d + MRP_STATION_COUNT + 1) = (uint8_t)((n + 1) >> 8);
	R16(s + SND_INDEX) = (uint16_t)n;
	e = d + MRS_SIZE * n + MRP_STATIONS;
	R8(e + MRS_NUMBER) = (uint8_t)R16(p + STN_NUMBER);
	R8(e + MRS_NUMBER + 1) = (uint8_t)(R16(p + STN_NUMBER) >> 8);
	os_mac_copy((uint8_t *)(uintptr_t)(e + MRS_ADDR), (const uint8_t *)(uintptr_t)p);
	R8(e + MRS_STREAMS) = R8(s + SND_STREAMS);
	R8(e + MRS_BSS) = R8(s + SND_BSS);
	v = 0;
	if (R32(CUR_WIDTH) > 4 && R8(STA(R16(p + STN_NUMBER)) + ASSOC_PEER + PEER_WIDTH) >= 3)
		v = 1;
	R8(e + MRS_WIDE) = (uint8_t)v;
	R8(e + MRS_AGE) = 0xFF;
	R8(e + MRS_FRAMES) = 0;
	R8(e + MRS_FRAMES + 1) = 0;
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}

/* ------------------------------------------------------------------ 0xD480796C */
static inline uint32_t slot_bit(uint32_t m, uint32_t k)
{
	return k < 32 ? (m >> k) & 1 : 0;	/* the ARM register shift: 0 from 32 up */
}

/* the six bytes s[0..5] of an address go to the entry e of the table n (+4 + 0x20 * i: the entry's bytes are 0x20 apart) */
static void slot_put(uint32_t base, const uint8_t *s)
{
	uint32_t i;

	for (i = 0; i < 6; i++)
		R8(base + 4 + 0x20 * i) = s[i];
}

/* the 24 addresses at q go to the receiver, two by two; it stops for that time */
static __attribute__((noinline)) void own_addrs_load(uint32_t q)
{
	uint32_t w, i;

	w = R32(REG_RX_CTRL);
	R32(REG_RX_CTRL) = w & ~8u;
	os_delay(5);
	for (i = 0; i < 12; i++, q += 0x10) {
		R32(REG_FILTER_0) = R32(q);
		R32(REG_FILTER_1) = R32(q + 4);
		R32(REG_FILTER_2) = R32(q + 8);
		R32(REG_FILTER_3) = R32(q + 0xC);
		R32(REG_FILTER_WRITE) = (i & 1 ? 0x210 : 0x208) | i >> 1;
	}
	R32(REG_RX_CTRL) = w;
}

/* stock 0xD480796C (D48 image): the address s of an interface goes to the table n of OWN_ADDRS (n = 0), then the whole table goes to the receiver, which
 * stops for that time.
 * - f = 1: the place is the first one free in REG_BSS_MAP, from BSS_HIGHEST on; -1 when there is none. In the full state (0x20 places) f = 0 fails
 * - else, f = 0: the place is k
 * Returns the place, 0 without s. With the interrupts masked. */
uint32_t os_own_addr_put(uint32_t n, const uint8_t *s, uint32_t f, uint32_t k)
{
	const uint32_t base = OWN_ADDRS + 0xC0 * n;
	uint32_t o, st, r4 = 0, m, t, e;
	uint32_t found = 0;

	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	st = R32(OWN_ADDRS + 4 * n);
	if (st == 0x20) {
		if (s != 0) {
			if (f != 1)
				goto fail;
			r4 = R8(BSS_HIGHEST + n);
			m = R32(REG_BSS_MAP);
			t = 0x20 - r4;
			t = (int32_t)t > 0 ? t & 1 : 0;
			e = r4 + t;
			if ((int32_t)e > (int32_t)r4) {
				do {
					if (slot_bit(m, r4) == 0) {
						found = 1;
						break;
					}
					r4++;
				} while ((int32_t)e > (int32_t)r4);
			}
			if (!found) {
				r4 = e;
				if ((int32_t)e >= 0x20)
					goto fail;
				for (;;) {
					if (slot_bit(m, r4) == 0)
						break;
					if (slot_bit(m, r4 + 1) == 0) {
						r4 += 1;
						break;
					}
					r4 += 2;
					if ((int32_t)r4 >= 0x20)
						goto fail;
				}
			}
			if (r4 == 0xFFFFFFFFu)
				goto fail;
			slot_put(base + r4, s);
		}
	} else if (s != 0 && f == 0) {
		slot_put(base + k, s);
		r4 = k;
	}
	own_addrs_load(base + 4);
	cpsr_write_c(o);
	return r4;
fail:
	cpsr_write_c(o);
	return 0xFFFFFFFFu;
}

/* ------------------------------------------------------------------ 0xD48071FC */
/* stock 0xD48071FC (D48 image): the beacon clock from the interfaces that are on. The shortest interval (BSS_INTERVAL_MIN) is cut into 20 slots (or, without
 * BSS_SLOTS_20, into 1 to 16 by
 * the number of interfaces): their length goes to REG_BEACON_INTERVAL. Each interface gets the power of 2 that fits its interval best (BSS_INTERVAL_LOG) and
 * its interval becomes a multiple of
 * the slot; with more than 8 interfaces they all take the shortest. os_tsf_align puts the clock back on the new intervals. */
uint32_t os_beacon_clock_set(void)
{
	uint32_t shortest = 1000, u, i, count, slots_20, e, lg, q, slots, whole, mk, nb, v;
	uint32_t again = R32(BCN_REALIGN);

	for (i = 0; i < 16; i++) {
		e = R16(BSS_INTERVALS + 2 * i);
		if (e != 0 && (R8(BSS_ON + i) & 1) != 0 && e < shortest)
			shortest = e;
	}
	shortest = (uint16_t)shortest;
	R16(BSS_INTERVAL_MIN) = (uint16_t)shortest;
	count = R8(BSS_HIGHEST);
	for (i = 0; i < 16; i++) {
		e = R16(BSS_INTERVALS + 2 * i);
		if (e == 0 || (R8(BSS_ON + i) & 1) == 0)
			continue;
		if (count > 8)
			R16(BSS_INTERVALS + 2 * i) = (uint16_t)shortest;
		lg = 0;
		q = ROM_UDIV(R16(BSS_INTERVALS + 2 * i), R16(BSS_INTERVAL_MIN));
		if ((int32_t)q > 1) {
			do {
				q += q >> 31;
				lg++;
				q = (uint32_t)((int32_t)q >> 1);
			} while ((int32_t)q > 1);
		}
		R8(BSS_INTERVAL_LOG + i) = (uint8_t)lg;
		slots_20 = R8(BSS_SLOTS_20);
		again = 1;
		u = R16(BSS_INTERVAL_MIN);
		if (slots_20 != 0)
			slots = 20;
		else if (count > 8)
			slots = 16;
		else if (count > 4)
			slots = 8;
		else if (count > 2)
			slots = 4;
		else if (count > 1)
			slots = 2;
		else
			slots = 1;
		q = ROM_UDIV(u, slots);
		R32(REG_BEACON_INTERVAL) = q;
		R32(REG_TIMER_LOAD) = 0x10;
		R32(REG_BEACON_GUARD) = (q << 10) - 0x800;
		if (count != 0) {
			R32(MAC_REGS + 0x614) = 0;
			R32(REG_TIMER_LOAD) = 8;
			nb = (i & 7) << 2;
			lg &= 0xF;
			mk = ~(0xFu << nb);
			v = lg << nb;
			R32(REG_BSS_LOG) = (R32(REG_BSS_LOG) & mk) | v;
			if (i > 7)
				R32(REG_BSS_LOG_8) = v | (mk & R32(REG_BSS_LOG_8));
		}
		whole = q * slots;
		R16(BSS_INTERVALS + 2 * i) = (uint16_t)(ROM_UDIV(R16(BSS_INTERVALS + 2 * i), whole) * whole);
	}
	R32(BCN_REALIGN) = again;
	return BSS_HIGHEST;
}

/* ------------------------------------------------------------------ 0xD4807414 / 0xD4807514 */
/* 1 << (k & 0xFF) as the ARM register shift: 0 from 32 up */
static inline uint32_t chan_bit(uint32_t k)
{
	return (uint32_t)((k & 0xE0) == 0) << (k & 31);
}

/* stock 0xD4807414 (D48 image): the interface a is on (0xFF: none): BSS_ON, the register of the beacons (or BCN_MAP_KEPT while BCN_STOPPED), REG_BSS_MAP,
 * then the beacon clock.
 * Bit 3 of the register REG_RX_CTRL is set last; its value is returned. */
uint32_t os_iface_on(uint32_t a)
{
	uint32_t o, n, bit = chan_bit(a), v;

	if (a == 0xFF)
		return a;
	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	n = a & 0xFF;
	R8(BSS_ON + n) = (uint8_t)(R8(BSS_ON + n) | 1);
	if (R8(BSS_SLOTS_20) != 0) {
		if (R32(BCN_STOPPED) == 1) {
			R32(BCN_MAP_KEPT) = R32(BCN_MAP_KEPT) | bit;
		} else {
			R32(REG_BSS_GROUP) = R32(REG_BSS_GROUP) | 0x300;
			R32(REG_BEACON_MAP) = R32(REG_BEACON_MAP) | bit;
		}
	} else if (n < 8) {
		if (n < R8(BSS_LOWEST))
			R8(BSS_LOWEST) = (uint8_t)n;
		R32(REG_BSS_GROUP) = R32(REG_BSS_GROUP) | chan_bit(n & 7) | 0x100;
	} else {
		v = R8(BSS_LOWEST_8);
		if (v > n || v < 8)
			R8(BSS_LOWEST_8) = (uint8_t)n;
	}
	cpsr_write_c(o);
	R32(REG_BSS_MAP) = R32(REG_BSS_MAP) | bit;
	os_iface_highest();
	os_beacon_slots_trim();
	os_beacon_clock_set();
	v = R32(REG_RX_CTRL) | 8;
	R32(REG_RX_CTRL) = v;
	return v;
}

/* stock 0xD4807514 (D48 image): the interface a is off (0xFF: none): the reverse of os_iface_on. */
uint32_t os_iface_off(uint32_t a)
{
	uint32_t o, b, bit = chan_bit(a), n, c;

	if (a == 0xFF)
		return a;
	b = a & 0xFF;
	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	if (R8(BSS_SLOTS_20) != 0) {
		if (R32(BCN_STOPPED) == 1)
			R32(BCN_MAP_KEPT) = R32(BCN_MAP_KEPT) & ~bit;
		else
			R32(REG_BEACON_MAP) = R32(REG_BEACON_MAP) & ~bit;
	} else if (b < 8) {
		if (R8(BSS_LOWEST) == b) {
			n = b + 1;
			if (n < 8) {
				do {
					c = R8(BSS_ON + n);
					if ((c & 1) != 0) {
						R8(BSS_LOWEST) = (uint8_t)n;
						break;
					}
					n++;
				} while (n < 8);
			}
		}
		R32(REG_BSS_GROUP) = R32(REG_BSS_GROUP) & ~chan_bit(b & 7);
	} else if (R8(BSS_LOWEST_8) == b) {
		n = b + 1;
		if (n < 16) {
			do {
				c = R8(BSS_ON + n);
				if ((c & 1) != 0) {
					R8(BSS_LOWEST_8) = (uint8_t)n;
					break;
				}
				n++;
			} while (n < 16);
		}
	}
	cpsr_write_c(o);
	R8(BSS_ON + b) = (uint8_t)(R8(BSS_ON + b) & ~1u);
	R32(REG_BSS_MAP) = R32(REG_BSS_MAP) & ~chan_bit(b);
	os_iface_highest();
	os_beacon_slots_trim();
	return os_beacon_clock_set();
}

/* ------------------------------------------------------------------ 0xD48049E0 */
/* stock 0xD48049E0 (D48 image): the frames heard (HRD), from RNG_READ to RNG_WRITE of MEASURE_RING, are counted in REPORT_STATIONS (HST). Only those of the kind 1 are,
 * and, when the host gave addresses (MEASURE_ADDRS of them, 8 bytes apart from ENT_ADDRS on), whose BSSID is one of them.
 * The place of a station is looked for from the last byte of its address on, 256 tries: its level becomes the mean of the old one and of the new one. A new station takes
 * a free place and is counted in MEASURE_FOUND. Returns the ring. */
uint32_t os_stations_heard(void)
{
	const uint32_t T = REPORT_STATIONS, B = RSSI_POWERS;
	uint32_t m[3];
	uint32_t P, E, i, n, found, idx, k, ent, c;

	P = R32(MEASURE_RING);
	R32(P + RNG_BUSY) = 1;
	if (R32(P + RNG_READ) == R32(P + RNG_WRITE))
		goto done;
	do {
		E = R32(R32(MEASURE_RING) + RNG_READ);
		if ((R8(E + HRD_KIND) & 3) == 1) {
			n = R32(MEASURE_ADDRS);
			found = 1;
			if (n != 0) {
				i = 0;
				for (;;) {
					os_mac_dup((const uint8_t *)(uintptr_t)(ENT_ADDRS + 8 * i), (uint8_t *)m);
					E = R32(R32(MEASURE_RING) + RNG_READ);
					if (R16(E + HRD_BSSID_2) == (uint16_t)m[1])
						found = R32(E + HRD_BSSID) == m[0];
					else
						found = 0;
					i = (uint16_t)(i + 1);
					if (i >= R32(MEASURE_ADDRS)) {
						break;
					}
					if (found)
						break;
				}
			}
			if (found) {
				E = R32(R32(MEASURE_RING) + RNG_READ);
				idx = R8(E + HRD_ADDR_5);
				os_mac_dup((const uint8_t *)(uintptr_t)E, (uint8_t *)m);
				k = 1;
				for (;;) {
					ent = T + HST_SIZE * idx;
					c = R8(ent + HST_FRAMES);
					if (c == 0) {
						E = R32(R32(MEASURE_RING) + RNG_READ);
						R8(ent + HST_LEVEL) = R8(B + R8(E + HRD_RSSI));
						R8(ent + HST_FRAMES) = 1;
						os_memcpy((uint8_t *)(uintptr_t)ent, (const uint8_t *)(uintptr_t)R32(R32(MEASURE_RING) + RNG_READ), 12);
						R32(MEASURE_FOUND) = R32(MEASURE_FOUND) + 1;
						break;
					}
					if (R16(ent + HST_ADDR_2) == (uint16_t)m[1] && R32(ent + HST_ADDR) == m[0]) {
						R8(ent + HST_FRAMES) = (uint8_t)(R8(T + HST_SIZE * idx + HST_FRAMES) + 1);
						E = R32(R32(MEASURE_RING) + RNG_READ);
						R8(ent + HST_LEVEL) = (uint8_t)((R8(ent + HST_LEVEL) + R8(B + R8(E + HRD_RSSI))) >> 1);
						break;
					}
					k = (uint16_t)(k + 1);
					idx = (idx + 1) & 0xFF;
					if (k >= 0x100)
						break;
				}
			}
		}
		P = R32(MEASURE_RING);
		R32(P + RNG_READ) = R32(P + RNG_READ) + HRD_SIZE;
		if (R32(P + RNG_READ) > R32(P + RNG_END))
			R32(P + RNG_READ) = R32(P + RNG_START);
		R32(P + RNG_COUNT) = R32(P + RNG_COUNT) + 1;
	} while (R32(P + RNG_READ) != R32(P + RNG_WRITE));
done:
	P = R32(MEASURE_RING);
	R32(P + RNG_BUSY) = 0;
	return P;
}
