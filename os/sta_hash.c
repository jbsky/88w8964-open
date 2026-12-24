/* sta_hash.c - stations found by their address: hash, moves, removal */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- the hash binder 0x29114 */

/* the record k equals the key of the table head: g6 = (hw 6 & hw 0), g4 = hw 4, g2 = (hw 2 & ~2) of DP_STATE against (hw 0 of k & ~2), hw 2, hw 4 & hw 0 */
static inline int key_match(uint32_t k, uint32_t g0, uint32_t g2, uint32_t g4, uint32_t g6)
{
	return g6 == (g0 & R16(k + 4)) && g4 == R16(k + 2) && g2 == (R16(k) & ~2u);
}

/* Not in the stock: the group key of a mesh neighbour.  The keys 383 .. 443 of the table have no user in the firmware: two per station (the old and the new one during a
 * renewal), for the stations 0 .. MESH_KEY_LAST. */
#define MESH_KEYS 383
#define MESH_KEY_LAST 29

/* the station r has a key: its frames must come encrypted.  The stock adds the bit instead of setting it, so a second key takes it away: the data of the station, taken for frames in
 * error, then go to the host one by one, and nearly nothing gets through at 5 GHz.  Step key1 (OS_KEY_AGAIN), not in the stock: the bit is set. */
static inline void rx_protected(uint32_t r)
{
	R16(r + STN_RX_FC) = R16(r + STN_RX_FC) | 0x4000;
}

/* KEYR_CIPHER for the cipher m of the command */
static inline uint32_t cipher_code(uint32_t m)
{
	return m == 1 ? 3 : m == 2 ? 4 : m == 4 ? 5 : m == 5 ? 7 : m == 6 ? 8 : 9;
}

/* the node r is a mesh neighbour: its second address is its own (TYPE_MESH in os/phy_bringup.c) */
static inline int is_mesh(uint32_t r)
{
	return R16(r + STN_ADDR) == R16(r + STN_BSSID) && R16(r + STN_ADDR_1) == R16(r + STN_BSSID_1) && R16(r + STN_ADDR_2) == R16(r + STN_BSSID_2);
}

/* the packet numbers of the group key a of the station r, in its 17 windows for the frames to a group, go back to 0 */
static inline void grp_replay_reset(uint32_t r, uint32_t a)
{
	uint32_t i, p;

	for (i = 0; i < 17; i++) {
		p = R32(r + i * 4 + STN_RXQ_GROUP);
		if (p != 0) {
			p += a * 8;
			R16(p + RXQ_PN) = 0;
			R32(p + RXQ_PN_HIGH) = 0;
		}
	}
}

/* the group key a (0 .. 3) of the neighbour r goes to a key of its own; returns r, 0 when there is none */
static uint32_t mesh_group_key(uint32_t r, uint32_t src, uint32_t m, uint32_t a, uint32_t len)
{
	uint32_t n = R16(r + STN_NUMBER), j = MESH_KEYS + 2 * n + (a & 1), t = R32(KEY_TABLE) + (j << 5);

	if (n > MESH_KEY_LAST || a > 3)
		return 0;
	os_memmove_lib((uint8_t *)(uintptr_t)(R32(KEY_MEMORY) + (j << 5)), (const uint8_t *)(uintptr_t)src, len);
	R8(t + KEYR_CIPHER) = cipher_code(m);
	R16(t + KEYR_PN_LOW) = 0;
	R32(t + KEYR_PN_HIGH) = 0;
	grp_replay_reset(r, a);
	R32(r + a * 4 + STN_RX_KEYS) = t;
	return r;
}

/* stock 0x29114 (k, src, m, a, len, idx, f; the stock pushes r0-r3 and r4-fp, ip, lr, so it never leaves r12 changed; r1-r3 are scratch).
 * With j = a + 4 idx and the table head DP_STATE (G):
 * m = 0: a above 3 returns k.  When the key of k matches the head, the record X = word [G[0x208] + 261 * idx * 256 + 0x2C] gets bit 14 of its halfword +0x1C,
 * its byte +0x20 = a when f is set, the words X + 4 a + 0x30 / 0x40 take t = G[0x214] + 32 j, the byte t + 8 = 1 (len = 5) or 2, and the result is
 * os_memmove(G[0xD8] + 32 j, src, len); else os_hash_find_masked(1, k) = r (0: 0 is returned) gets the words r + 4 a + 0x30 / 0x40 = t, bit 14 of its halfword +0x1C
 * and its byte +0x20 = a (f set), and r is returned.
 * m != 0: with idx = 0x10 a matching key returns k.  m = 1 sets len = 0x20.  f = 0: the record r = find(1, k) (0 returned) takes the copy to G[0xD8] + 0x860 + 32
 * hw[r + 0x18],
 * its byte +0x20 clears and its halfword +0x1C gains 0x4000, the 17 records pointed to by r + 4 i + 0x64 get their halfword +0x1C and word +0x1E cleared, 17 is returned.
 * f set, idx != 0x10: copy to G[0xD8] + 128 idx, the record X as above gets the byte +0x20 = a and 0x4000 added to its halfword +0x1C, X is returned.  f set, idx =
 * 0x10: r =
 * find(1, k) (0 returned) gets the words +0x44 / +0x48 = G[0x214] + 0x800, the byte of it at +8 takes 3 / 4 / 5 / 7 / 8 / 9 (m = 1 / 2 / 4 / 5 / 6 / other), the record
 * Y = [r + 4 a + 0x40] gets its halfword +2 and word +4 cleared, the 17 records [r + 4 i + 0xA8] (when set) their halfword +0x1C + 8 a and word +0x1E + 8 a
 * cleared, and the result is the copy to
 * G[0xD8] + 0x800.
 * Not in the stock: f = 2 (a key to receive with, see 0x34D2C) and k a mesh neighbour: mesh_group_key(). */
uint32_t os_key_station_bind(uint32_t k, uint32_t src, uint32_t m, uint32_t a, uint32_t len, uint32_t idx, uint32_t f)
{
	uint32_t g0 = R16(DP_STATE), g4 = R16(OWN_ADDR_1), g6 = R16(OWN_ADDR_2) & g0, g2 = R16(OWN_ADDR) & ~2u;
	uint32_t j, t, x, r, i, p, key;

	if (m == 0) {
		j = a + idx * 4;
		if (a > 3)
			return k;
		if (key_match(k, g0, g2, g4, g6)) {
			x = R32(R32(STA_ROWS) + idx * 261 * 256 + 0x2C);
			R16(x + STN_RX_FC) = R16(x + STN_RX_FC) | 0x4000;
			if (f != 0)
				R8(x + STN_KEY) = a;
			t = R32(KEY_TABLE) + (j << 5);
			R32(x + a * 4 + STN_TX_KEYS) = t;
			R32(x + a * 4 + STN_RX_KEYS) = t;
			R8(t + KEYR_CIPHER) = len == 5 ? 1 : 2;
			return os_memmove_lib((uint8_t *)(uintptr_t)(R32(KEY_MEMORY) + (j << 5)), (const uint8_t *)(uintptr_t)src, len);
		}
		r = os_hash_find_masked(1, (const uint16_t *)(uintptr_t)k);
		if (r == 0)
			return 0;
		t = R32(KEY_TABLE) + (j << 5);
		R32(r + a * 4 + STN_TX_KEYS) = t;
		R32(r + a * 4 + STN_RX_KEYS) = t;
		R16(r + STN_RX_FC) = R16(r + STN_RX_FC) | 0x4000;
		if (f != 0)
			R8(r + STN_KEY) = a;
		return r;
	}
	if (idx == 0x10 && key_match(k, g0, g2, g4, g6))
		return k;
	if (m == 1)
		len = 0x20;
	if (f == 0) {
		r = os_hash_find_masked(1, (const uint16_t *)(uintptr_t)k);
		if (r == 0)
			return 0;
		os_memmove_lib((uint8_t *)(uintptr_t)(R32(KEY_MEMORY) + 0x860 + (R16(r + STN_NUMBER) << 5)), (const uint8_t *)(uintptr_t)src, len);
		R8(r + STN_KEY) = 0;
		rx_protected(r);
		for (i = 0; i < 17; i++) {
			p = R32(r + i * 4 + STN_RXQ);
			if (p != 0) {
				R16(p + RXQ_PN) = 0;
				R32(p + RXQ_PN_HIGH) = 0;
			}
		}
		return 17;
	}
	if (f == 2) {
		r = os_hash_find_masked(1, (const uint16_t *)(uintptr_t)k);
		if (r != 0 && is_mesh(r))
			return mesh_group_key(r, src, m, a, len);
	}
	if (idx != 0x10) {
		os_memmove_lib((uint8_t *)(uintptr_t)(R32(KEY_MEMORY) + (idx << 7)), (const uint8_t *)(uintptr_t)src, len);
		x = R32(R32(STA_ROWS) + idx * 261 * 256 + 0x2C);
		R8(x + STN_KEY) = a;
		rx_protected(x);
		return x;
	}
	r = os_hash_find_masked(1, (const uint16_t *)(uintptr_t)k);
	if (r == 0)
		return 0;
	t = R32(KEY_TABLE) + 0x800;
	R32(r + STN_RX_KEYS + 4) = t;
	R32(r + STN_RX_KEYS + 8) = t;
	R8(t + KEYR_CIPHER) = cipher_code(m);
	key = R32(r + a * 4 + STN_RX_KEYS);
	R16(key + KEYR_PN_LOW) = 0;
	R32(key + KEYR_PN_HIGH) = 0;
	grp_replay_reset(r, a);
	return os_memmove_lib((uint8_t *)(uintptr_t)(R32(KEY_MEMORY) + (idx << 7)), (const uint8_t *)(uintptr_t)src, len);
}

/* ---- the lists of rates of the stations */

void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
uint32_t os_alloc_pool1(uint32_t size, uint32_t align);
uint32_t os_tx_chains(void);
uint32_t os_rate_entry(uint32_t x);

/* stock 0x3FFB8: the memory of RATE_LISTS (128 bytes for each of the 316 stations), cleared; TRIED_RATES gets four rates whose tries add up to 15; the group
 * frames and the management frames (GROUP_RATE, MGMT_RATE) go at the lowest rate of the band: 1 Mbit/s, or 6
 * at 5 GHz. Returns 0. */
uint32_t os_rate_lists_init(void)
{
	uint32_t i, w, n, a, b, c, f;

	os_memset_std((uint8_t *)TRIED_RATES, 0, 0x20);
	os_memset_std((uint8_t *)TRIED_RATES_2, 0, 0x10);
	os_memset_std((uint8_t *)GROUP_RATE, 0, 0x18);
	a = os_alloc_pool1(316 * 128, 0x20);
	R32(RATE_LISTS) = a;
	if (a == 0)
		return 0;
	os_memset_std((uint8_t *)a, 0, 316 * 128);
	for (i = 0; i < 4; i++)
		R8(TRIED_RATES + RCE_SIZE * i + RCE_CHAINS) = os_tx_chains();
	R32(TRIED_RATES) = (R32(TRIED_RATES) & ~0x7F33) | 0xF11;
	b = (R32(TRIED_RATES + RCE_NUMBER) & ~0xF0000) | 0x10000;
	R32(TRIED_RATES + RCE_NUMBER) = b;
	R32(TRIED_RATES + RCE_SIZE) = (R32(TRIED_RATES + RCE_SIZE) & ~0x7F33) | 0xD11;
	c = (R32(TRIED_RATES + RCE_SIZE + RCE_NUMBER) & ~0xF0000) | 0x20000;
	R32(TRIED_RATES + RCE_SIZE + RCE_NUMBER) = c;
	w = R32(TRIED_RATES + RCE_SIZE * 2);
	n = ((c >> 16) & 15) + ((b >> 16) & 15);
	R32(TRIED_RATES + RCE_SIZE * 2) = (w & ~0x7F33) | 0x11;
	w = (R32(TRIED_RATES + RCE_SIZE * 2 + RCE_NUMBER) & ~0xF0000) | 0x60000;
	R32(TRIED_RATES + RCE_SIZE * 2 + RCE_NUMBER) = w;
	n += (w >> 16) & 15;
	R32(TRIED_RATES + RCE_SIZE * 3) = (R32(TRIED_RATES + RCE_SIZE * 3) & ~0x7F33) | 0x500;
	w = R32(TRIED_RATES + RCE_SIZE * 3 + RCE_NUMBER);
	n = 15 - n;
	R32(TRIED_RATES + RCE_SIZE * 3 + RCE_NUMBER) = (w & ~0xF0000) | ((n & 15) << 16);
	for (i = 0; i < 2; i++) {
		uint32_t e = GROUP_RATE + 12 * i;

		R32(e) = R32(e) & ~0x73;
		R8(e + 3) = os_tx_chains();
		f = R32(CUR_BAND);
		w = R32(e) & ~0x7F00;
		if (f != 0)
			w += 0x500;
		R32(e) = w;
		R32(e + 8) = os_rate_entry(w);
	}
	R32(RATE_LAST_CLEARED) = 0;
	return 0;
}
/* ------------------------------------------------------------------ 0x359F8 */
/* stock 0x359F8: build a 0x9C-byte request on the stack (halfwords +0, +2, +4 = halfwords +8, +0xA, +0xC of the record a,
 * halfword +6 = bytes +0xE, +0xF of it, 0x94 bytes from +0x10 of a at +8) and enter it in the hash table as type 2 with its
 * own address as value (0x2E01C reads such a value back as a record pointer; the stock leaves it pointing into the dead
 * frame, which is kept).  The stock frame is 0x9C bytes below the saved lr, i.e. the request sits at the entry stack
 * pointer - 0xA0.  gcc gives a 0x98-byte local exactly that spot (push {lr}, sub sp, #0x9C: nothing is live across the
 * copy, so no callee-saved register is pushed) and the last four bytes of the 0x94-byte copy go into the pad word the
 * frame keeps above it (a 0x9C-byte local would get a 0xA4 frame and sit 4 bytes lower); the value passed is the address
 * of the local, the same as the stock one for that layout only. */
uint32_t os_peer_enter_cmd(const uint8_t *a)
{
	struct {
		uint16_t k[4];
		uint8_t d[0x90];
	} b;

	b.k[3] = (uint16_t)(a[0xE] | a[0xF] << 8);
	b.k[0] = R16((uintptr_t)a + 8);
	b.k[1] = R16((uintptr_t)a + 0xA);
	b.k[2] = R16((uintptr_t)a + 0xC);
	os_memcpy(b.d, a + 0x10, 0x94);
	return os_hash_add(2, b.k, (uint32_t)(uintptr_t)&b);
}

/* ---- the station hash and the station / queue bookkeeping.  The scheduler block DP_STATE holds the station hash table
 * (pointer at +0x4C), the free list of hash nodes (+0x50), the current station (+0x44), the pool of freed stations (+0x108 and +0x840) and the
 * per-state heads of the station lists (+0x644 + 4 * n). The block TX_READY holds a counter (+0x34) and a bit mask of the busy queues (+0x36). None
 * of the five functions returns a value that a caller reads (checked on every call site) */

/* the item e goes in front of the list l; the list's bit is set in the busy mask when the list was empty */
static inline void list_push_front(uint32_t e, uint32_t l)
{
	R32(e + TXQ_READY_NEXT) = R32(l + RLIST_FIRST);
	if (R32(l + RLIST_FIRST) == 0) {
		R32(l + RLIST_LAST) = e;
		R16(QUEUES_READY) = R16(l + RLIST_BIT) | R16(QUEUES_READY);
	}
	R32(l + RLIST_FIRST) = e;
}

/* the item e goes at the end of the list l, whose bit is set in the busy mask when it was empty */
static inline void list_append(uint32_t e, uint32_t l)
{
	if (R32(l + RLIST_FIRST) == 0) {
		R32(l + RLIST_FIRST) = e;
		R16(QUEUES_READY) = R16(l + RLIST_BIT) | R16(QUEUES_READY);
	} else {
		R32(R32(l + RLIST_LAST) + TXQ_READY_NEXT) = e;
	}
	R32(l + RLIST_LAST) = e;
}

/* a station waiting on its own slot (STN_READY_NEXT == 1) is chained at the head of the list of its BSS' number, STN_READY_NEXT keeping the previous head */
static inline void sta_requeue(uint32_t sta)
{
	uint32_t bss, n;

	if (R32(sta + STN_READY_NEXT) != 1)
		return;
	bss = R32(sta + STN_BSS);
	n = bss != 0 ? R8(bss + BSS_NUMBER) : 0;
	R32(sta + STN_READY_NEXT) = R32(BSS_READY_LISTS + 4 * n);
	R32(BSS_READY_LISTS + 4 * n) = sta;
}

/* ------------------------------------------------------------------ 0x3FD34 */
/* stock 0x3FD34: the entries (HNODE) of the address mac, bit 0 of its first byte ignored, and of the kind `owner` (0 = of all kinds) leave the table of the
 * addresses and are free again. */
void os_hash_flush(uint32_t owner, const uint16_t *mac)
{
	uint32_t s, prev, n;
	uint32_t m0 = R16((uintptr_t)mac) & ~1u, m1 = R16((uintptr_t)mac + 2), m2 = R16((uintptr_t)mac + 4);

	s = (0x257 * m0 + 0x2E3 * m1 + 0x3D7 * m2) * 0x403024;
	prev = R32(HASH_BUCKETS) + 4 * (uint16_t)(((uint64_t)s * 0x3FD) >> 32);
	for (n = R32(prev); n != 0;) {
		if (R16(n + HNODE_ADDR_2) == R16((uintptr_t)mac + 4) && R16(n + HNODE_ADDR_1) == R16((uintptr_t)mac + 2) && R16(n + HNODE_ADDR) == m0 && (R8(n + HNODE_KIND) == owner || owner == 0)) {
			R32(n + HNODE_VALUE) = 0;
			R32(prev) = R32(n + HNODE_NEXT);
			R32(n + HNODE_NEXT) = R32(HASH_FREE);
			R32(HASH_FREE) = n;
			n = R32(prev);
		} else {
			prev = n;
			n = R32(n + HNODE_NEXT);
		}
	}
}

/* ------------------------------------------------------------------ 0x308B4 */
/* stock 0x308B4: puts the queues that wait in a group in order (the chain ends at 0, or at a queue that is in no list, which counts in the word COUNT_QUEUE_END and
 * stops the
 * scan).  A queue of a station that is awake, with nothing to give back and units still to schedule, stays: the best priority (table 0x48825) first, the others at the end;
 * one that cannot be sent by a group (no aggregation, a control frame to send, its station left the group) goes to its own ready list; any other one leaves, and a station
 * that sleeps with nothing on the air goes back to the list of its interface.  Then the first one has its turn; when `go` is not 0 it goes to the head of its ready list.
 * Returns nothing (no caller reads r0). */
void os_queue_sort(uint32_t grp, uint32_t go)
{
	uint32_t e = R32(grp + MUG_FIRST), next, sta, st;
	int32_t best = -1, pr;

	R32(grp + MUG_FIRST) = 0;
	while (e != 0) {
		next = R32(e + TXQ_READY_NEXT);
		if (next == 1) {
			R32(COUNT_QUEUE_END) = R32(COUNT_QUEUE_END) + 1;
			break;
		}
		sta = R32(e + TXQ_STA);
		st = R8(sta + STN_SLEEP);
		if (st == 0 && R8(e + TXQ_REAP) == 0 && R8(e + TXQ_SCHEDULED) < R8(e + TXQ_LEVEL)) {
			if (R8(e + TXQ_AMPDU_MAX) == 1 || R8(e + TXQ_CONTROL) != 0 || R32(sta + STN_GROUP) != grp) {
				list_push_front(e, R32(e + TXQ_READY_LIST));
			} else {
				pr = (int8_t)R8(0x48825 + R8(e + TXQ_TID));
				if (pr > best) {
					R32(e + TXQ_READY_NEXT) = R32(grp + MUG_FIRST);
					best = pr;
					if (R32(grp + MUG_FIRST) == 0)
						R32(grp + MUG_LAST) = e;
					R32(grp + MUG_FIRST) = e;
				} else {
					R32(e + TXQ_READY_NEXT) = 0;
					R32(R32(grp + MUG_LAST) + TXQ_READY_NEXT) = e;
					R32(grp + MUG_LAST) = e;
				}
			}
		} else {
			if (st > 1 && R8(sta + STN_AIR) == 0)
				sta_requeue(sta);
			R32(e + TXQ_READY_NEXT) = 1;
		}
		e = next;
	}
	e = R32(grp + MUG_FIRST);
	R8(grp + MUG_CHANGED) = 0;
	R32(grp + MUG_CURRENT) = e;
	if (e != 0 && go != 0) {
		R32(grp + MUG_FIRST) = R32(e + TXQ_READY_NEXT);
		list_push_front(e, R32(e + TXQ_READY_LIST));
	}
}

/* ------------------------------------------------------------------ 0x32F08 */
/* a station that sleeps gets a service: state `st` (2 or 3) for at most `left` frames; one more in the active count, and it is put on the list of its BSS */
static inline void sta_enter(uint32_t sta, uint32_t left, uint32_t st)
{
	R8(sta + STN_SERVICE_LEFT) = left;
	R8(sta + STN_SERVICE_TRIES) = 0;
	R8(sta + STN_SLEEP) = st;
	R16(QUEUES_ACTIVE) = R16(QUEUES_ACTIVE) + 1;
	if (R8(sta + STN_AIR) == 0)
		sta_requeue(sta);
}

/* the station leaves its BSS (and the following ones of the BSS chain whose count is not zero): the BSS count goes down, the station is taken out of the chain
 * of its BSS and the eight entries of its table that are idle and last in line are put back at the end of their list */
static void bss_release(uint32_t sta)
{
	uint32_t bss = R32(sta + STN_BSS), unlink, p, next, link, e;
	uint32_t seen_empty = 0;
	int32_t i;

	for (;;) {
		if (R8(sta + STN_SLEEP) > 1)
			R16(QUEUES_ACTIVE) = R16(QUEUES_ACTIVE) - 1;
		if (R16(sta + STN_AID) != 0) {
			R16(bss + BSS_ASLEEP) = R16(bss + BSS_ASLEEP) - 1;
			R8(sta + STN_SLEEP) = 0;
			unlink = 1;
		} else {
			seen_empty = 1;
			unlink = R16(bss + BSS_ASLEEP) == 1;
			if (unlink) {
				R16(bss + BSS_ASLEEP) = 0;
				R8(sta + STN_SLEEP) = 0;
			}
		}
		if (unlink) {
			link = R32(sta + STN_HELD_NEXT);
			if (link != 1) {
				next = R32(sta + STN_HELD_PREV);
				if (link == 0)
					R32(bss + BSS_HELD_LAST) = next;
				else
					R32(link + STN_HELD_PREV) = next;
				if (next != 0)
					R32(next + STN_HELD_NEXT) = link;
				else
					R32(bss + BSS_HELD_FIRST) = link;
				R32(sta + STN_HELD_NEXT) = 1;
			}
			e = R32(sta + STN_QUEUES);
			for (i = 0; i < 8; i++, e += TXQ_SIZE) {
				if (R8(e + TXQ_SCHEDULED) < R8(e + TXQ_LEVEL) && R32(e + TXQ_READY_NEXT) == 1) {
					p = R32(e + TXQ_READY_LIST);
					R32(e + TXQ_READY_NEXT) = 0;
					list_append(e, p);
				}
			}
		}
		sta = R32(bss + BSS_GROUP_STA);
		if (sta == 0 || (R16(sta + STN_AID) == 0 && seen_empty))
			return;
	}
}

/* the station joins its BSS (and the following stations of the BSS chain that are idle): state 1, the BSS count goes up, the station goes at the end of the
 * chain of its BSS when its capability byte says so, and the item its queue is serving, when it is idle, goes on its own list */
static void bss_join(uint32_t sta, uint32_t bss)
{
	uint32_t prev, grp, cur, d;

	for (;;) {
		R8(sta + STN_SLEEP) = 1;
		R16(bss + BSS_ASLEEP) = R16(bss + BSS_ASLEEP) + 1;
		d = R8(sta + STN_POLL_LEVEL + (R32(sta + STN_POLL_QUEUES) == 0));
		if (d != 0 && R32(sta + STN_HELD_NEXT) == 1) {
			prev = R32(bss + BSS_HELD_LAST);
			R32(sta + STN_HELD_PREV) = prev;
			R32(sta + STN_HELD_NEXT) = 0;
			if (prev != 0)
				R32(prev + STN_HELD_NEXT) = sta;
			else
				R32(bss + BSS_HELD_FIRST) = sta;
			R32(bss + BSS_HELD_LAST) = sta;
		}
		grp = R32(sta + STN_GROUP);
		if (grp != 0) {
			cur = R32(grp + MUG_CURRENT);
			if (cur != 0) {
				R8(grp + MUG_CHANGED) = 1;
				if (R8(cur + TXQ_REAP) == 0) {
					if (R32(grp + MUG_FIRST) == cur) {
						R32(grp + MUG_FIRST) = R32(cur + TXQ_READY_NEXT);
						list_push_front(cur, R32(cur + TXQ_READY_LIST));
					} else if (R32(cur + TXQ_READY_NEXT) == 1) {
						list_push_front(cur, R32(cur + TXQ_READY_LIST));
					}
				}
			}
		}
		sta = R32(bss + BSS_GROUP_STA);
		if (sta == 0 || R8(sta + STN_SLEEP) != 0)
			return;
	}
}

/* stock 0x32F08: the sleep state of the station sta (STN_SLEEP) after its frame f, received in the window win of its class (0 = none), or, for the empty
 * frame RX_DEL_FRAME, because it is deleted: then it is awake.
 * - a PS-Poll of a station that sleeps, and has queues delivered that way: its queues of STN_POLL_QUEUES give one frame (state 2);
 * - a frame whose sender says that it sleeps: a station that was awake falls asleep; for one that sleeps, a frame of a class that triggers opens a service
 *   period of STN_SERVICE_MAX frames of its queues of STN_TRIGGER_QUEUES (state 3);
 * - any other frame wakes it up. */
void os_sta_sleep(uint32_t sta, uint32_t win, uint32_t f)
{
	uint32_t control, st;

	if (R32(RX_DEL_FRAME) == f) {
		bss_release(sta);
		return;
	}
	control = R16(f + RXF_CONTROL);
	st = R8(sta + STN_SLEEP);
	if ((control & 0xFF) == FC_PS_POLL) {
		if (st == 1 && R32(sta + STN_POLL_QUEUES) != 0)
			sta_enter(sta, 1, 2);
	} else if (control & FC_SLEEPS) {
		if (st == 0)
			bss_join(sta, R32(sta + STN_BSS));
		else if (st == 1 && win != 0 && (R8(win + RXQ_FLAGS) & WINDOW_TRIGGERS) && R32(sta + STN_TRIGGER_QUEUES) != 0)
			sta_enter(sta, R8(sta + STN_SERVICE_MAX), 3);
	} else if (st != 0) {
		bss_release(sta);
	}
}

/* ------------------------------------------------------------------ 0x33464 */
/* stock 0x33464: frees the station sta (unless its STN_AID is already 0xFFFE or more: free, or on its way to be): its hash nodes owned by anyone go, it leaves its BSS when it
 * has a state, STN_AID becomes 0xFFFE; then, with the IRQs masked, the eight entries of its table that hold something and are idle (0) or waiting (1) are marked 5
 * (the idle ones chained on the list TX_REAP_LIST), and the station is chained on STA_DEL_DONE.  Last, its queue sta + 0xF8 (if any) is cut loose from it: the three words
 * +4..+0xC of the queue that name the station are cleared; when fewer than two others are left the queue is freed, otherwise it is sorted again.
 * Returns nothing (no caller reads r0). */
void os_sta_free(uint32_t sta)
{
	uint32_t irq, pool, e, grp, w, n = 0, o;
	int32_t i;

	if (R16(sta + STN_AID) >= 0xFFFE)
		return;
	os_hash_flush(1, (const uint16_t *)(uintptr_t)sta);
	if (R8(sta + STN_SLEEP) != 0)
		os_sta_sleep(sta, 0, R32(RX_DEL_FRAME));
	R16(sta + STN_AID) = 0xFFFE;
	irq = cpsr_read();
	cpsr_write_c(irq | 0xC0);
	e = R32(sta + STN_QUEUES);
	pool = R32(TX_REAP_LIST);
	for (i = 0; i < 8; i++, e += TXQ_SIZE) {
		w = R32(e + TXQ_FRAMES);
		R32(e + TXQ_LIMITS) = 0;
		if (w != 0 && R8(e + TXQ_REAP) < 2) {
			if (R8(e + TXQ_REAP) == 0) {
				R32(e + TXQ_REAP_NEXT) = pool;
				pool = e;
			}
			R8(e + TXQ_REAP) = 5;
		}
	}
	R32(TX_REAP_LIST) = pool;
	R32(sta + STN_DEL_NEXT) = R32(STA_DEL_DONE);
	R32(STA_DEL_DONE) = sta;
	cpsr_write_c(irq);
	grp = R32(sta + STN_GROUP);
	if (grp == 0)
		return;
	R32(sta + STN_GROUP) = 0;
	for (o = MUG_STATIONS + 8; o >= MUG_STATIONS; o -= 4) {
		w = R32(grp + o);
		if (w == sta)
			R32(grp + o) = 0;
		else if (w != 0)
			n++;
	}
	if ((int32_t)n < 2)
		(void)os_mu_unit_free((uint8_t *)(uintptr_t)grp);
	else
		os_queue_sort(grp, 1);
}

/* ------------------------------------------------------------------ 0x39CF8 */
/* the element of the buffer after the element at e (tag, length, body); addresses are plain numbers: a null element must stay testable */
static inline uint32_t ie_next(uint32_t e)
{
	return e + 2 + R8(e + IE_BYTES);
}

/* the first element (IE) `id` from e on; 0xFFFFFFFF when there is none before base + len */
static inline uint32_t ie_find(uint32_t e, uint32_t base, uint32_t len, uint32_t id)
{
	while (R8(e + IE_ID) != id) {
		e = ie_next(e);
		if ((int32_t)(e - base) >= (int32_t)len)
			return 0xFFFFFFFF;
	}
	return e;
}

/* stock 0x39CF8: in the elements (IE) from `first` on, the three low bits of v go to the protection byte of the element HT operation, and to that of the
 * makers BCN_OUI_HT and BCN_OUI_HT_2
 * if one of them is behind it. The walk is bounded by the length of the beacon of the interface 0. */
void os_ht_patch(uint32_t first, uint32_t v)
{
	uint32_t ht, e, len, b;

	len = R16(R32(BCN_FRAME_0) + HDR_BYTES);
	if (len == 0)
		return;
	ht = ie_find(first, first, len, 0x3D);
	if (ht == 0xFFFFFFFF || ht == 0)
		return;
	b = (v & 7) | (R8(ht + IE_HT_PROTECTION) & ~7u);
	R8(ht + IE_HT_PROTECTION) = b;
	len = R16(R32(BCN_FRAME_0) + HDR_BYTES);
	if (len == 0)
		return;
	e = ie_find(ht, ht, len, 0xDD);
	for (;;) {
		if (e == 0xFFFFFFFF || e == 0)
			return;
		if (R8(e + IE_OUI_TYPE) == 0x34)
			break;
		e = ie_next(e);
		e = ie_find(e, e, len, 0xDD);
	}
	if (os_memcmp_i8((const uint8_t *)(uintptr_t)(e + IE_OUI), (const uint8_t *)BCN_OUI_HT_2, 3) != 0 || os_memcmp_i8((const uint8_t *)(uintptr_t)(e + IE_OUI), (const uint8_t *)BCN_OUI_HT, 3) == 0)
		R8(e + IE_OUI_HT_PROTECTION) = b;
	else
		R8(e + IE_OUI_HT_PROTECTION_2) = b;
}

uint32_t os_hash_find_masked(uint32_t a, const uint16_t *p);
void os_sta_free(uint32_t sta);
uint32_t os_beacon_tail_set(uint32_t n, const uint8_t *src);
uint32_t os_probe_tail_set(uint32_t n, const uint8_t *src);
uint32_t os_power_codes_set(const uint8_t *t, uint32_t n);

/* stock 0x2959C: the station of the address mac in the hash 1, freed when found (its only caller ignores r0). */
void os_sta_drop(const uint16_t *mac)
{
	uint32_t s = os_hash_find_masked(1, mac);

	if (s != 0)
		os_sta_free(s);
}
/* stock 0x359B8 (p = a host command, HCH): by its first halfword, 0: os_beacon_tail_set with what follows, for its interface; 1: os_probe_tail_set; another one: nothing, returns
 * p. */
uint32_t os_tail_element_cmd(uint32_t p)
{
	uint32_t t = R8(p + HCH_DATA) | R8(p + HCH_DATA + 1) << 8;

	if (t == 0)
		return os_beacon_tail_set(R8(p + HCH_BSS), (const uint8_t *)(uintptr_t)(p + HCH_DATA + 2));
	if (t == 1)
		return os_probe_tail_set(R8(p + HCH_BSS), (const uint8_t *)(uintptr_t)(p + HCH_DATA + 2));
	return p;
}

/* stock 0x3F604 (the callback of the posts of 0x35A64): the record t = p + 0x10 gets at +3 a fresh os_tx_chains()
 * when a first one is below it; os_power_codes_set(t, halfword p + 0xE); the count +4 of the owner *p raised and
 * returned. */
uint32_t os_power_codes_apply(uint32_t p)
{
	uint8_t *t = (uint8_t *)(uintptr_t)(p + 0x10);
	uint32_t n = R16(p + 0xE), o = R32(p), c;

	if (os_tx_chains() < t[3])
		t[3] = (uint8_t)os_tx_chains();
	os_power_codes_set(t, n);
	c = R32(o + 4) + 1;
	R32(o + 4) = c;
	return c;
}
