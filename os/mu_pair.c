/* mu_pair.c - multi-user: which stations go together */
#include "map.h"
#include "firmware.h"
#include "../named/named.h"
#include "records.h"

/* ---- 0xD4809A50 (a pair of stations proposed as a group) */

#define ROM_UDIV(n, d) (STOCK(ROM_DIVIDE, uint32_t (*)(uint32_t, uint32_t))((n), (d)))

static inline uint32_t le32b(uint32_t a)
{
	return u16le(a) | u16le(a + 2) << 16;
}

/* stock 0xD4809A50: the pair p (MRL) of the report is proposed to the host as a group (MRG), f = 1 when the two stations already are one. - Nothing when they
 * have more than LINK_LEAK_MAX in common. - Without f, and unless they are the last ones of a list whose length is not a multiple of 3, each may be in a
 * limited number of pairs (MRS_PAIRS), 2 or 3 more than four times its rank in the list, from 0 to 1: the stations at the start of the list do not take all
 * the places. - Its value is the number of frames that wait for both, 20 % more with f, 55 % more for the last ones. There is room for 62 groups: the new one
 * takes the place of the lowest value, when it has more. r0 of its only caller is not used. */
void os_mu_group_pair(uint32_t p, uint32_t f)
{
	uint32_t s = R32(LINK_REPORT), n = u16le(s + MRP_STATION_COUNT), m = n - 1, i, j, a, b, ca, cb, pct, end = 0, c, lo, hi, idx, e, k;

	if (le32b(p + MRL_LEAK) > R32(LINK_LEAK_MAX))
		return;
	i = u16le(p + MRL_FIRST);
	j = u16le(p + MRL_SECOND);
	a = s + MRP_STATIONS + i * MRS_SIZE;
	b = s + MRP_STATIONS + j * MRS_SIZE;
	ca = (ROM_UDIV(i * 4, m) + 2) & 0xFF;
	cb = (ROM_UDIV(j * 4, m) + 3) & 0xFF;
	pct = f ? 20 : 0;
	switch (n - 3 * (uint32_t)(((uint64_t)n * 0xAAAAAAABu) >> 33)) {	/* n mod 3, as the stock (no libgcc) */
	case 1:
		end = (i + 4 == n && j + 3 == n) || i + 2 == n;
		break;
	case 2:
		end = i + 2 == n;
		break;
	}
	if (end)
		pct += 55;
	if (!end && !f && (R8(a + MRS_PAIRS) >= ca || R8(b + MRS_PAIRS) >= cb))
		return;
	if (pct > 100)
		pct = 100;
	c = u16le(a + MRS_FRAMES) + u16le(b + MRS_FRAMES);
	c += c * pct / 100;
	if (R32(LINK_LOWEST_COST) >= c)
		return;
	lo = u16le(a + MRS_NUMBER);
	hi = u16le(b + MRS_NUMBER);
	if (hi < lo) {
		k = lo;
		lo = hi;
		hi = k;
	}
	idx = R16(s + MRP_GROUP_COUNT);
	if (idx >= 62) {
		R16(s + MRP_GROUP_COUNT) = idx - 1;
		idx = R8(LINK_LOWEST);
	}
	e = s + MRP_GROUPS + idx * MRG_SIZE;
	R16(e + MRG_STATION) = lo;
	R16(e + MRG_STATION_2) = hi;
	R16(e + MRG_STATION_3) = 0;
	R16(e + MRG_VALUE) = c;
	R8(e + MRG_SET_FF) = 0xFF;
	R8(e + MRG_BSS) = R8(a + MRS_BSS);
	R8(e + MRG_FLAGS) = 0;
	R16(LINK_COSTS + idx * 2) = c;
	R8(a + MRS_PAIRS) = R8(a + MRS_PAIRS) + 1;
	R8(b + MRS_PAIRS) = R8(b + MRS_PAIRS) + 1;
	if (f)
		R8(e + MRG_FLAGS) = R8(e + MRG_FLAGS) | 1;
	k = (R16(s + MRP_GROUP_COUNT) + 1) & 0xFFFF;
	R16(s + MRP_GROUP_COUNT) = k;
	if (k < 62)
		return;
	R8(LINK_LOWEST) = 0;
	R32(LINK_LOWEST_COST) = R16(LINK_COSTS);
	for (k = 1; k < 62; k++) {
		if (R16(LINK_COSTS + k * 2) < R32(LINK_LOWEST_COST)) {
			R32(LINK_LOWEST_COST) = R16(LINK_COSTS + k * 2);
			R8(LINK_LOWEST) = k;
		}
	}
}

/* ---- 0xD4809D54 (three stations proposed as a group) */

/* a constant of the original firmware that this file alone reads, kept at its address: tools/named.py writes it there, tools/os.ld keeps it out of
 * the linked code, which reads it by address */
/* 0xD480B980, 6 B: IJK: the first three stations: 0, 1, 2 */
const uint16_t walk_start_d480b980[3] NAMED(0xD480B980) = {
	0x0000, 0x0001, 0x0002
};

uint32_t os_mu_may_group(uint32_t a, uint32_t b);

#define IJK 0xD480B980u

/* the pair of the stations w and w + n is MRP_PAIR(row_half(w) + n - 1) */
static inline int32_t row_half(uint32_t w)
{
	uint32_t t = w * (599 - w);

	return (int32_t)(t + (t >> 31)) >> 1;
}

/* the stations i, j and k of the list, in this order: see os_mu_group_triples */
static void link_triple(uint32_t i, uint32_t j, uint32_t k)
{
	uint32_t ti = R8(LINK_GROUPS + i), tk = R8(LINK_GROUPS + k), tj = R8(LINK_GROUPS + j);
	uint32_t wi = R16(LINK_INDEXES + 2 * i), wj = R16(LINK_INDEXES + 2 * j), wk = R16(LINK_INDEXES + 2 * k);
	uint32_t s = R32(LINK_REPORT), a = s + MRP_STATIONS + MRS_SIZE * wi, b = s + MRP_STATIONS + MRS_SIZE * wj, c = s + MRP_STATIONS + MRS_SIZE * wk;
	uint32_t same, end = 0, bonus, h, m, ea, eb, ec, g, sum, cost, x, y, z, q, idx, e, n3, r;
	int32_t half;

	if (R8(a + MRS_STREAMS) + R8(b + MRS_STREAMS) + R8(c + MRS_STREAMS) > 3)
		return;
	if (!os_mu_may_group(a, b) || !os_mu_may_group(b, c) || !os_mu_may_group(a, c))
		return;
	same = ti != 0xFF && ti == tj && ti == tk;
	bonus = same ? 30 : 0;
	/* i a multiple of 3 (as the stock, no libgcc) and i, j, k consecutive: the end of a row unless the count
	 * of nodes is 4 more than i modulo 256 */
	if (i - 3 * (uint32_t)(((uint64_t)i * 0xAAAAAAABu) >> 33) == 0 && i + 1 == j && j + 1 == k &&
	    ((u16le(s + MRP_STATION_COUNT) - i) & 0xFF) != 4) {
		end = 1;
		bonus += 55;
	}
	if (!end && !same) {
		h = u16le(s + MRP_STATION_COUNT);
		m = h - 1;
		ea = (ROM_UDIV(wi * 4, m) + 2) & 0xFF;
		eb = (ROM_UDIV(wj * 4, m) + 3) & 0xFF;
		ec = (ROM_UDIV(wk * 4, m) + 4) & 0xFF;
		if (R8(a + MRS_TRIPLES) >= ea || R8(b + MRS_TRIPLES) >= eb || R8(c + MRS_TRIPLES) >= ec)
			return;
	}
	/* what each two of them have in common */
	g = R32(LINK_LEAK_MAX);
	half = row_half(wi);
	if (le32b(MRP_PAIR(s - MRL_SIZE, wj - wi + half) + MRL_LEAK) > g)
		return;
	if (le32b(MRP_PAIR(s - MRL_SIZE, wk - wj + row_half(wj)) + MRL_LEAK) > g)
		return;
	if (le32b(MRP_PAIR(s - MRL_SIZE, wk - wi + half) + MRL_LEAK) > g)
		return;
	q = s + MRP_GROUP_COUNT;
	sum = u16le(a + MRS_FRAMES) + u16le(b + MRS_FRAMES);
	/* the third node is never at the address 0 in practice: the stock tests it, so does the open code */
	if (c) {
		sum += u16le(c + MRS_FRAMES);
		z = u16le(c + MRS_NUMBER);
		n3 = 1;
	} else {
		z = 0;
		n3 = 0;
	}
	if (bonus > 100)			/* the stock clamps; 85 at most is reached, never taken */
		bonus = 100;
	cost = sum + sum * bonus / 100;
	if (R32(LINK_LOWEST_COST) >= cost)
		return;
	/* the three station numbers sorted */
	x = u16le(a + MRS_NUMBER);
	y = u16le(b + MRS_NUMBER);
	if (y < x) {
		r = x;
		x = y;
		y = r;
	}
	if (n3) {
		if (x > z) {
			r = x;
			x = z;
			z = r;
		}
		if (y > z) {
			r = y;
			y = z;
			z = r;
		}
	}
	idx = R16(q);
	if (idx >= 62) {
		R16(q) = idx - 1;
		idx = R8(LINK_LOWEST);
	}
	e = q + (MRP_GROUPS - MRP_GROUP_COUNT) + idx * MRG_SIZE;
	R16(e + MRG_STATION) = x;
	R16(e + MRG_STATION_2) = y;
	R16(e + MRG_STATION_3) = z;
	R16(e + MRG_VALUE) = cost;
	R8(e + MRG_SET_FF) = 0xFF;
	R8(e + MRG_BSS) = R8(a + MRS_BSS);
	R8(e + MRG_FLAGS) = 0;
	R16(LINK_COSTS + idx * 2) = cost;
	if (n3) {
		R8(a + MRS_TRIPLES) = R8(a + MRS_TRIPLES) + 1;
		R8(b + MRS_TRIPLES) = R8(b + MRS_TRIPLES) + 1;
		R8(c + MRS_TRIPLES) = R8(c + MRS_TRIPLES) + 1;
	} else {
		R8(a + MRS_PAIRS) = R8(a + MRS_PAIRS) + 1;
		R8(b + MRS_PAIRS) = R8(b + MRS_PAIRS) + 1;
	}
	if (same)
		R8(e + MRG_FLAGS) = R8(e + MRG_FLAGS) | 1;
	idx = (R16(q) + 1) & 0xFFFF;
	R16(q) = idx;
	if (idx < 62)
		return;
	R8(LINK_LOWEST) = 0;
	R32(LINK_LOWEST_COST) = R16(LINK_COSTS);
	for (idx = 1; idx < 62; idx++) {
		if (R16(LINK_COSTS + idx * 2) < R32(LINK_LOWEST_COST)) {
			R32(LINK_LOWEST_COST) = R16(LINK_COSTS + idx * 2);
			R8(LINK_LOWEST) = idx;
		}
	}
}

/* stock 0xD4809D54 (l = the list MU_PENDING): each three stations of the list, three at least, are looked at as os_mu_group_pair does for two. They are
 * proposed as a group when: - they have the same interface and the same MRS_WIDE, and three spatial streams at most, all together; - no two of them have more
 * than LINK_LEAK_MAX in common; - each has room (MRS_TRIPLES), unless they already are a group (30 % more value), or are three neighbours that begin at a
 * multiple of 3 without four stations left from there (55 % more). */
void os_mu_group_triples(uint32_t l)
{
	uint32_t ij = R32(IJK), kk = R32(IJK + 4), i = ij & 0xFFFF, j = ij >> 16, k = kk & 0xFFFF, n, p, idx = 0;
	int32_t nj;

	if (R32(l + LST_COUNT) < 3)
		return;
	p = R32(l + LST_FIRST);
	do {
		R16(LINK_INDEXES + 2 * idx) = R16(p - SND_PENDING_NEXT + SND_INDEX);
		R8(LINK_GROUPS + idx) = R8(p - SND_PENDING_NEXT + SND_GROUP);
		idx++;
		n = R32(l + LST_COUNT);
		p = R32(p);
	} while (n > idx);
	for (;;) {
		link_triple(i, j, k);
		n = R16(l + LST_COUNT);
		k = (k + 1) & 0xFFFF;
		if (n > k)
			continue;
		j = (j + 1) & 0xFFFF;
		nj = (int32_t)n - 1;
		if ((int32_t)j < nj) {
			k = (j + 1) & 0xFFFF;
			continue;
		}
		i = (i + 1) & 0xFFFF;
		if ((int32_t)n - 2 <= (int32_t)i)
			break;
		j = (i + 1) & 0xFFFF;
		k = (j + 1) & 0xFFFF;
	}
}

/* ---- 0xD4808490 (the report made, with the groups proposed) */

uint32_t os_mu_groups_clear(void);
void os_mu_group_pair(uint32_t p, uint32_t f);
void os_mu_group_triples(uint32_t l);

static inline uint32_t le32(uint32_t a)
{
	return u16le(a) | u16le(a + 2) << 16;
}

static inline void put16(uint32_t a, uint32_t v)
{
	R8(a) = v;
	R8(a + 1) = v >> 8;
}

static inline void put32(uint32_t a, uint32_t v)
{
	R8(a) = v;
	R8(a + 1) = v >> 8;
	R8(a + 2) = v >> 16;
	R8(a + 3) = v >> 24;
}

/* the stations of the report brought up to date; SND_LOAD is the mean of its last value and of the frames that wait now. As in the stock, the list is not
 * looked at for its end: only the count of the report stops the turn */
static void report_fill(uint32_t buf)
{
	uint32_t node = R32(MU_STATE), i = 0, e, v, w;

	if (u16le(buf + MRP_STATION_COUNT) == 0)
		return;
	do {
		e = buf + MRP_STATIONS + MRS_SIZE * i;
		i++;
		v = R16(node + SND_LOAD);
		w = R32(node - STN_SOUNDING + STN_FRAMES);
		v = (v + w) * 50;
		R16(node + SND_LOAD) = (uint32_t)(((uint64_t)v * 0x51EB851F) >> 32) >> 5;
		put16(e + MRS_NUMBER, R16(node - STN_SOUNDING + STN_NUMBER));
		put16(e + MRS_FRAMES, R16(node - STN_SOUNDING + STN_FRAMES));
		R8(e + MRS_AGE) = R8(node + SND_AGE);
		put32(e + MRS_BEST, 0xFFFFFFFFu);
		R8(e + MRS_TRIPLES) = 0;
		R8(e + MRS_PAIRS) = 0;
		put16(e + MRS_MEASURED, R16(node + SND_COUNT));
		R16(node + SND_COUNT) = 0;
		node = R32(node + SND_NEXT);
	} while (u16le(buf + MRP_STATION_COUNT) > i);
}

/* the measures of the stations that wait for a pair get older; after MU_AGE_MAX passes the station leaves the list */
static void links_age(void)
{
	uint32_t node = R32(MU_PENDING), next, head, lim, c, last;

	if (R32(MU_PENDING_COUNT) == 0)
		return;
	do {
		head = R32(MU_PENDING);
		next = R32(node);
		lim = R8(MU_AGE_MAX);
		c = R16(node - SND_PENDING_NEXT + SND_AGE);
		last = head == next;
		if (c >= lim) {
			os_list_del((uint32_t *)(uintptr_t)(MU_PENDING), (uint32_t *)(uintptr_t)node);
			R16(node - SND_PENDING_NEXT + SND_AGE) = 0xFF;
		} else {
			R16(node - SND_PENDING_NEXT + SND_AGE) = c + 1;
		}
		if (last)
			return;
		node = next;
	} while (R32(MU_PENDING_COUNT) != 0);
}

/* what two stations have in common: for each stream of the one and each stream of the other, the sum over the 4 directions of the products of their energies
 * (SND_ENERGY); the largest one */
static uint32_t pair_score(uint32_t ra, uint32_t rb)
{
	uint32_t best = 0, la, lb, x, y, k, s;

	la = R16(ra + SND_STREAMS);
	if (la == 0)
		return 0;
	lb = R16(rb + SND_STREAMS);
	for (x = 0; la > x; x++) {
		if (lb == 0)
			continue;
		y = 0;
		do {
			s = 0;
			for (k = 0; k < 4; k++)
				s += R32(ra + SND_ENERGY + 12 * k + 4 * x) * R32(rb + SND_ENERGY + 12 * k + 4 * y);
			y++;
			if (s > best)
				best = s;
		} while (lb > y);
	}
	return best;
}

/* each two stations of the list that may go together are compared: same interface, same MRS_WIDE, three spatial streams at most. The pair is written in the
 * report, proposed as a group (os_mu_group_pair), and noted for each of them (MRS_BEST) when it is the best one yet. With two pairs or more, the groups of
 * three follow */
static void pairs_scan(uint32_t buf)
{
	uint32_t pc = buf + MRP_PAIR_COUNT, i = 0, a, n1, ra, rb, b, j, ea, eb, ia, ib0, idx, prod, p, sc, cur, w, f;

	put16(pc, 0);
	if (R32(MU_PENDING_COUNT) < 2)
		return;
	n1 = R32(MU_PENDING_COUNT) - 1;
	a = R32(MU_PENDING);
	if (n1 == 0)
		return;
	for (;;) {
		ra = a - SND_PENDING_NEXT;
		ea = buf + MRP_STATIONS + MRS_SIZE * R16(ra + SND_INDEX);
		w = le32(ea + MRS_BEST);
		cur = (int32_t)w < 0 ? 0xFFFFFFFFu : le32(MRP_PAIR(buf, w) + MRL_LEAK);
		j = i + 1;
		b = R32(a);
		if (R32(MU_PENDING_COUNT) > j) {
			do {
				rb = b - SND_PENDING_NEXT;
				ib0 = R16(rb + SND_INDEX);
				eb = buf + MRP_STATIONS + MRS_SIZE * ib0;
				if (R8(ea + MRS_WIDE) == R8(eb + MRS_WIDE) &&
				    R8(eb + MRS_STREAMS) + R8(ea + MRS_STREAMS) <= 3 &&
				    R8(ea + MRS_BSS) == R8(eb + MRS_BSS)) {
					ia = R16(ra + SND_INDEX);
					prod = (599 - ia) * ia;
					idx = ib0 - ia + ((int32_t)(prod + (prod >> 31)) >> 1) - 1;
					p = MRP_PAIR(buf, idx);
					put16(p + MRL_FIRST, ia);
					put16(p + MRL_SECOND, R16(rb + SND_INDEX));
					put32(p + MRL_LEAK, pair_score(ra, rb));
					f = 0;
					if (R8(ra + SND_GROUP) != 0xFF && R8(ra + SND_GROUP) == R8(rb + SND_GROUP))
						f = R8(ra - STN_SOUNDING + STN_GROUP_COUNT) == 2;
					os_mu_group_pair(p, f);
					sc = le32(p + MRL_LEAK);
					if (sc < cur) {
						put32(ea + MRS_BEST, idx);
						cur = sc;
					}
					w = le32(MRP_STATION(buf, R16(rb + SND_INDEX)) + MRS_BEST);
					if ((int32_t)w < 0 || sc < le32(MRP_PAIR(buf, le32(eb + MRS_BEST)) + MRL_LEAK))
						put32(eb + MRS_BEST, idx);
					put16(pc, u16le(pc) + 1);
				}
				j++;
				b = R32(b);
			} while (R32(MU_PENDING_COUNT) > j);
		}
		n1 = R32(MU_PENDING_COUNT) - 1;
		i++;
		a = R32(a);
		if (i >= n1)
			break;
	}
	if (u16le(pc) > 1)
		os_mu_group_triples(MU_PENDING);
}

/* stock 0xD4808490: the pass of the multi-user task that prepares the report to the host: its stations; then, when two or more were measured, what each two
 * of them have in common and the groups proposed. MU_REPORT_NEW asks os_mu_report_send to send it. Returns the result of ThreadX for the mutex. */
uint32_t os_mu_report_make(void)
{
	uint32_t r, buf;

	R32(MU_PAIR_COUNT) = R32(MU_PAIR_COUNT) + 1;
	R32(MU_PAIR_PASS) = R32(MU_PAIR_PASS) + 1;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 0xFFFFFFFFu);
	if (r != 0)
		return r;
	buf = R32(MU_REPORT_BUF);
	report_fill(buf);
	if (R32(MU_PENDING_COUNT) < 2) {
		links_age();
		return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
	}
	os_mu_groups_clear();
	buf = R32(MU_REPORT_BUF);
	pairs_scan(buf);
	buf = R32(MU_REPORT_BUF);
	put32(buf + MRP_PASS, R32(MU_PAIR_PASS));
	R8(MU_REPORT_NEW) = 1;
	links_age();
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}
