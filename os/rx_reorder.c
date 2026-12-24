/* rx_reorder.c - stock 88W8964 ARM functions rewritten in C: the reorder engine. */
#include "map.h"
#include "records.h"
#include "firmware.h"

uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n);

/* reorder state in the global block DP_STATE */
#define RO_LIMIT 0x80		/* below this count a young frame is released too */
#ifndef OS_RO_WAIT
#define OS_RO_WAIT 100000	/* as mac80211 */
#endif
#define RO_TIMEOUT OS_RO_WAIT

static inline uint32_t clz64(uint32_t lo, uint32_t hi)
{
	return hi ? (uint32_t)__builtin_clz(hi) : (lo ? (uint32_t)__builtin_clz(lo) : 32) + 32;
}

/* append the frames of one slot to the hand-up chain and unlink its first frame from the waiting list */
static inline void release_slot(uint32_t slot)
{
	uint32_t first = R32(slot + RXP_FIRST), next, prev;

	if (R32(RO_OUT_FIRST))
		R32(R32(RO_OUT_LAST) + RXD_OUT) = first;
	else
		R32(RO_OUT_FIRST) = first;
	R32(RO_OUT_LAST) = R32(slot + RXP_LAST);
	R32(RO_OUT_COUNT) += R16(slot + RXP_COUNT);
	next = R32(first + RXD_NEXT);
	prev = R32(first + RXD_PREV);
	R32(next + RXD_PREV) = prev;
	R32(prev + RXD_NEXT) = next;
}

static uint32_t suspended_in(uint32_t rec);
static uint32_t give_up_holes(uint32_t rec, uint32_t now);

/* stock 0x2CA54: the frames that have waited too long, in their window, for a frame before them. From the oldest one of RO_WAIT on, one that came 500 ms ago
 * or more, or any one when RO_DESC_FREE is empty and fewer than 128 frames wait for the host, makes its whole window go to the host, in order. The window
 * itself does not move: the hole stays open. As in the stock, a frame that waits in a window that says it holds none is looked at for ever.
 * Returns the first frame that still waits, or the head of the list.
 * OS_RO_ADVANCE, not in the stock: a client that gives a frame up without a block ack request leaves a hole that nothing closes, and in the stock
 * all that follows it waits 500 ms, again and again, until the window has gone by. Here the window moves past the hole when a frame
 * has waited for it RO_TIMEOUT (give_up_holes). Frames released early for want of descriptors leave their hole open as before: the missing frame may still
 * come. */
uint32_t os_ro_expire(void)
{
	uint32_t limit = R32(RO_DESC_FREE) ? 0 : RO_LIMIT;
	uint32_t now = R32(CLOCK_US);
	uint32_t head = RO_WAIT, f;

	while ((f = R32(head)) != head) {
		uint32_t rec, win;

		if (now - R32(f + RXD_TIME) < RO_TIMEOUT && R32(RO_OUT_COUNT) >= limit)
			return f;
		rec = R32(f + RXD_WINDOW);
		if (now - R32(f + RXD_TIME) >= RO_TIMEOUT && !suspended_in(rec)) {
			if (!give_up_holes(rec, now))
				return f;
			continue;
		}
		win = R16(rec + RXQ_START) >> 4;
		while (R32(rec + RXQ_PARKED + 4) | R32(rec + RXQ_PARKED)) {
			uint32_t hi = R32(rec + RXQ_PARKED + 4), lo = R32(rec + RXQ_PARKED);
			uint32_t lz = clz64(lo, hi);
			uint64_t m = ((uint64_t)hi << 32 | lo) - os_lsl64(1, 0, 63 - lz);

			R32(rec + RXQ_PARKED) = (uint32_t)m;
			R32(rec + RXQ_PARKED + 4) = (uint32_t)(m >> 32);
			release_slot(rec + RXQ_PLACES + ((lz + win) & 63) * 16);
		}
	}
	return head;
}

/* ---- the frames of RO_PENDING, decrypted, go to the host in their order (os_ro_rx, stock 0x2B5A0) */
uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint64_t os_lsr64(uint32_t lo, uint32_t hi, uint32_t n);

#define TAB_SUB 0x487A9		/* the same: how much shorter the body is, without its header and its MIC */

struct rx {
	uint32_t q, hdr, rec, slot, desc, buf, d;	/* d: position of the frame in the window, 0..0xFFF */
	uint32_t cur, da, sa;				/* body cursor and the addresses an A-MSDU subframe must match */
	int32_t len;					/* bytes left from the cursor */
};
enum { RX_FILE, RX_DROP, RX_STOP };

/* stock loops `mcr c7, c6, 1` over the cache lines of [from, to) */
static inline void dc_inval_range(uint32_t from, uint32_t to)
{
	uint32_t a;

	for (a = from & ~0x1FU; a < to; a += 0x20)
		dc_inval(a);
}

static inline uint32_t ctz64(uint32_t lo, uint32_t hi)
{
	return lo ? (uint32_t)__builtin_ctz(lo) : (hi ? (uint32_t)__builtin_ctz(hi) : 32) + 32;
}

static inline uint32_t slot_at(uint32_t rec, uint32_t pos, uint32_t win)
{
	return rec + RXQ_PLACES + ((pos + win) & 63) * 16;
}

/* slot of the lowest set bit of a map (the slot highest in the window) */
static inline uint32_t slot_lowest_bit(uint32_t rec, uint32_t lo, uint32_t hi, uint32_t win)
{
	return slot_at(rec, 63 - ctz64(lo, hi), win);
}

static inline void store64_lo_first(uint32_t a, uint64_t v)
{
	R32(a) = (uint32_t)v;
	R32(a + 4) = (uint32_t)(v >> 32);
}

static inline void store64_hi_first(uint32_t a, uint64_t v)
{
	R32(a + 4) = (uint32_t)(v >> 32);
	R32(a) = (uint32_t)v;
}

/* the same as release_slot() when the hand-up chain is known not to be empty */
static inline void release_slot_chained(uint32_t slot)
{
	uint32_t first = R32(slot + RXP_FIRST), next, prev;

	R32(R32(RO_OUT_LAST) + RXD_OUT) = first;
	R32(RO_OUT_LAST) = R32(slot + RXP_LAST);
	R32(RO_OUT_COUNT) += R16(slot + RXP_COUNT);
	next = R32(first + RXD_NEXT);
	prev = R32(first + RXD_PREV);
	R32(next + RXD_PREV) = prev;
	R32(prev + RXD_NEXT) = next;
}

/* a slot not on the waiting list (a frame handed up at once): chain it to the hand-up list */
static inline void hand_up_slot(uint32_t slot)
{
	uint32_t first = R32(slot + RXP_FIRST);

	if (R32(RO_OUT_FIRST))
		R32(R32(RO_OUT_LAST) + RXD_OUT) = first;
	else
		R32(RO_OUT_FIRST) = first;
	R32(RO_OUT_LAST) = R32(slot + RXP_LAST);
	R32(RO_OUT_COUNT) += R16(slot + RXP_COUNT);
}

/* hand up the frames of the slots at a position (leading zeros of the map) below limit, lowest position first.  hi_first: order of the two
 * stores that clear the bit; chained: the hand-up chain is known not to be empty */
static inline void hand_up_below(uint32_t rec, uint32_t limit, int hi_first, int chained)
{
	uint32_t win = R16(rec + RXQ_START) >> 4;

	for (;;) {
		uint32_t lo = R32(rec + RXQ_PARKED), hi = R32(rec + RXQ_PARKED + 4);
		uint32_t pos = clz64(lo, hi);
		uint64_t m;

		if ((int32_t)pos >= (int32_t)limit)
			return;
		m = ((uint64_t)hi << 32 | lo) - os_lsl64(1, 0, 63 - pos);
		if (hi_first)
			store64_hi_first(rec + RXQ_PARKED, m);
		else
			store64_lo_first(rec + RXQ_PARKED, m);
		if (chained)
			release_slot_chained(slot_at(rec, pos, win));
		else
			release_slot(slot_at(rec, pos, win));
	}
}

/* the packet number of the frame at a place becomes the last one of the key (0..3) in this window */
static inline void pn_save(uint32_t rec, uint32_t key, uint32_t slot)
{
	uint32_t p = rec + RXQ_PN + key * 8;

	R16(p) = R16(slot + RXP_PN);
	R32(p + 2) = R32(slot + RXP_PN_HIGH);
}

/* the window moves up by 0 < n < 64 slots: maps shift, the window start follows.  The packet number of the slot that leaves last is kept */
static inline void slide_partial(uint32_t rec, uint32_t n)
{
	uint32_t win = R16(rec + RXQ_START) >> 4;
	uint64_t keep = os_lsr64(~0U, ~0U, n), m;
	uint32_t lo = R32(rec + RXQ_PN_MAP) & ~(uint32_t)keep, hi = R32(rec + RXQ_PN_MAP + 4) & ~(uint32_t)(keep >> 32);

	if (lo | hi)
		pn_save(rec, R8(rec + RXQ_PN_KEY), slot_lowest_bit(rec, lo, hi, win));
	m = os_lsl64(R32(rec + RXQ_PN_MAP), R32(rec + RXQ_PN_MAP + 4), n);
	store64_lo_first(rec + RXQ_PN_MAP, m);
	m = os_lsl64(R32(rec + RXQ_PARKED), R32(rec + RXQ_PARKED + 4), n);
	store64_lo_first(rec + RXQ_PARKED, m);
	m = os_lsl64(R32(rec + RXQ_RECEIVED), R32(rec + RXQ_RECEIVED + 4), n);
	R32(rec + RXQ_RECEIVED) = (uint32_t)m;
	R32(rec + RXQ_RECEIVED + 4) = (uint32_t)(m >> 32);
	R16(rec + RXQ_START) = R16(rec + RXQ_START) + n * 16;
}

/* the window moves a whole turn: nothing is received any more, the window start is newwin */
static inline void slide_full(uint32_t rec, uint32_t newwin)
{
	uint32_t win = R16(rec + RXQ_START) >> 4, lo = R32(rec + RXQ_PN_MAP), hi = R32(rec + RXQ_PN_MAP + 4);

	if (lo | hi) {
		pn_save(rec, R8(rec + RXQ_PN_KEY), slot_lowest_bit(rec, lo, hi, win));
		store64_lo_first(rec + RXQ_PN_MAP, 0);
	}
	store64_lo_first(rec + RXQ_RECEIVED, 0);
	R16(rec + RXQ_START) = newwin;
}

/* the block ack request hdr moves the window rec of its class to the sequence number it gives, handing up what is in order on the way */
static inline void bar_move_window(uint32_t hdr, uint32_t rec)
{
	uint32_t n = ((R16(hdr + HDR_SIZE + BAQ_SEQ) - R16(rec + RXQ_START)) >> 4) & 0xFFF, limit;

	if (n >= 0x40) {
		n = n < 0xFC0 ? 0x40 : 0;
		limit = n;
	} else {
		uint64_t m = os_lsl64(R32(rec + RXQ_RECEIVED), R32(rec + RXQ_RECEIVED + 4), n);

		limit = clz64(~(uint32_t)m, ~(uint32_t)(m >> 32)) + n;
	}
	hand_up_below(rec, limit, 1, 0);
	if (n == 0x40)
		slide_full(rec, R16(hdr + HDR_SIZE + BAQ_SEQ));
	else if (n)
		slide_partial(rec, n);
}

/* a frame beyond the window (d > 0x3F): move the window up so that it fits.  Returns 1 when the frame is dropped (an old retry) */
static inline int window_make_room(uint32_t hdr, uint32_t rec, uint32_t d)
{
	uint32_t n;

	if (d < 0x7F) {
		n = d - 0x3F;
	} else {
		if (d >= 0xFC0 && (R16(hdr + HDR_CONTROL) & FC_RETRY))
			return 1;
		n = 0x40;
	}
	hand_up_below(rec, n, 0, 0);
	if (n == 0x40) {
		slide_full(rec, (R16(hdr + HDR_SEQ) & ~0xFU) - 0x3F0);
	} else {
		if (n < 0x10 && R32(rec + RXQ_RECEIVED + 4) >= 0xFFFF0000 && R32(rec + RXQ_PARKED + 4) < 0x10000)
			n = 0x10;
		slide_partial(rec, n);
	}
	return 0;
}

/* an A-MSDU half posted in this record: its place in the window is counted again when it goes on, so the window must not move */
static uint32_t suspended_in(uint32_t rec)
{
	return R32(RO_SUSP) != 0 && R32(RO_SUSP_SLOT) - (rec + RXQ_PLACES) < 64 * 16;
}

/* the window moves past the last frame parked for RO_TIMEOUT or more, and past the frames received in order after it: all that was parked there is handed up.  The holes
 * before that frame are as old as it is; a younger hole after it stays open.  Returns how far the window moved, 0 = no such frame */
static uint32_t give_up_holes(uint32_t rec, uint32_t now)
{
	uint32_t win = R16(rec + RXQ_START) >> 4, pos, n = 0;
	uint64_t map = (uint64_t)R32(rec + RXQ_PARKED + 4) << 32 | R32(rec + RXQ_PARKED), recv;

	for (pos = 0; pos < 64; pos++) {
		if ((map >> (63 - pos) & 1) && now - R32(R32(slot_at(rec, pos, win) + RXP_FIRST) + RXD_TIME) >= RO_TIMEOUT)
			n = pos + 1;
	}
	if (n == 0)
		return 0;
	recv = (uint64_t)R32(rec + RXQ_RECEIVED + 4) << 32 | R32(rec + RXQ_RECEIVED);
	while (n < 64 && (recv >> (63 - n) & 1))
		n++;
	hand_up_below(rec, n, 0, 0);
	if (n == 64)
		slide_full(rec, R16(rec + RXQ_START) + 64 * 16);
	else
		slide_partial(rec, n);
	return n;
}

static inline uint32_t window_pos(uint32_t hdr, uint32_t rec)
{
	return ((R16(hdr + HDR_SEQ) - R16(rec + RXQ_START)) >> 4) & 0xFFF;
}

/* take an empty buffer of the host for the descriptor desc, the last one of the block: an entry is its address and the word given back with it (RXD_USER).  0 when the pool or its buffer is empty */
static inline int pool_take(uint32_t desc, uint32_t *buf)
{
	uint32_t blk = R32(RO_POOL);
	int32_t n = (int32_t)R32(blk + HBLK_COUNT);

	if (n <= 0)
		return 0;
	n--;
	R32(blk + HBLK_COUNT) = n;
	if (n == 0)
		R32(RO_POOL) = R32(blk + HBLK_NEXT);
	R32(desc + RXD_USER) = R32(blk + HBLK_SIZE + n * 8 + 4);
	*buf = R32(blk + HBLK_SIZE + n * 8);
	return *buf != 0;
}

/* the packet number of the frame was used before, or does not fit with those around it: the host gets it as it is, with that reason */
static inline void reject_frame(struct rx *x)
{
	R32(x->q + ROF_CTRL) = (R32(x->q + ROF_CTRL) & ~0x1FU) | CASE_BAD_PN;
	R32(x->desc + RXD_CTRL) = R32(x->desc + RXD_CTRL) | CASE_BAD_PN;
	R8(x->q + ROF_FORM) = FORM_FRAME;
	R8(x->q + ROF_SPECIAL) = 0;
	R16(x->q + ROF_BYTES_MAX) = 0xE0;
}

/* the packet number of the frame (RXP_PN of its place), given with the key of that index: it must be above the one of the frame before it in the window, or the last one that
 * was kept when there is none, and below the one of the frame after it.  Without a window, it must be above the last one */
static inline void pn_check(struct rx *x, uint32_t key)
{
	uint32_t rec = x->rec, slot = x->slot, hi = R32(slot + RXP_PN_HIGH), lo = R16(slot + RXP_PN);

	if (R8(rec + RXQ_FLAGS) & WINDOW_WAITS) {
		uint32_t pl = R32(rec + RXQ_PN_MAP), ph = R32(rec + RXQ_PN_MAP + 4), win = R16(rec + RXQ_START) >> 4, old = R8(rec + RXQ_PN_KEY);
		uint64_t keep;
		uint32_t ml, mh;
		uint64_t m;

		if (old != key) {
			if (pl | ph) {
				pn_save(rec, old, slot_lowest_bit(rec, pl, ph, win));
				pl = ph = 0;
				store64_lo_first(rec + RXQ_PN_MAP, 0);
			}
			R8(rec + RXQ_PN_KEY) = key;
		}
		keep = os_lsr64(~0U, ~0U, x->d);
		ml = (uint32_t)keep & pl;
		mh = (uint32_t)(keep >> 32) & ph;
		if (ml | mh) {			/* the nearest tracked slot after this one */
			uint32_t next = slot_at(rec, clz64(ml, mh), win);

			if (hi != R32(next + RXP_PN_HIGH) ? hi >= R32(next + RXP_PN_HIGH) : lo >= R16(next + RXP_PN)) {
				reject_frame(x);
				return;
			}
		}
		m = ((uint64_t)ph << 32 | pl) - ((uint64_t)mh << 32 | ml);
		if ((uint32_t)m | (uint32_t)(m >> 32)) {	/* the nearest tracked slot before it */
			uint32_t prev = slot_lowest_bit(rec, (uint32_t)m, (uint32_t)(m >> 32), win);

			if (R32(prev + RXP_PN_HIGH) != hi ? R32(prev + RXP_PN_HIGH) >= hi : R16(prev + RXP_PN) >= lo) {
				reject_frame(x);
				return;
			}
		} else {
			uint32_t sh = R32(rec + RXQ_PN_HIGH + key * 8), sl = R16(rec + RXQ_PN + key * 8);

			if (!(sh != hi ? sh < hi : sl < lo) && !(lo == 0 && hi == 0)) {
				reject_frame(x);
				return;
			}
		}
		m = os_lsl64(1, 0, 63 - x->d) + ((uint64_t)ph << 32 | pl);
		R32(rec + RXQ_PN_MAP + 4) = (uint32_t)(m >> 32);
		R32(rec + RXQ_PN_MAP) = (uint32_t)m;
	} else {
		R8(rec + RXQ_PN_KEY) = key;
		if (lo || hi) {
			uint32_t sh = R32(rec + RXQ_PN_HIGH + key * 8), sl = R16(rec + RXQ_PN + key * 8);

			if (sh != hi ? sh >= hi : sl >= lo) {
				reject_frame(x);
				return;
			}
		}
		R16(rec + RXQ_PN + key * 8) = lo;
		R32(rec + RXQ_PN_HIGH + key * 8) = R32(slot + RXP_PN_HIGH);
	}
}

/* the header of the cipher, before the body: its packet number goes to the place of the frame and is checked.  A frame in fragments keeps its MIC, which the cipher unit leaves
 * at its end: the length told to the host counts it */
static inline void cipher_prep(struct rx *x)
{
	uint32_t hdr = x->hdr, slot = x->slot, cur = x->cur, key = 0, cipher;
	int check = 1;

	cipher = R8(R32(x->q + ROF_KEY) + KEYR_CIPHER);
	switch (cipher) {
	case 3:			/* TKIP */
		R8(slot + RXP_PN) = R8(cur + CIH_TKIP_LOW);
		R8(slot + RXP_PN + 1) = R8(cur + CIH_PN_LOW);
		R32(slot + RXP_PN_HIGH) = R32(cur + CIH_PN_HIGH);
		key = R8(cur + CIH_KEY) >> 6;
		if (R16(hdr + HDR_CONTROL) & FC_MORE_FRAGMENTS) {
			x->len += 0xC;
			R16(hdr + HDR_BYTES) = R16(hdr + HDR_BYTES) + 4;
		} else if (R8(hdr + HDR_SEQ) & 0xF) {
			R16(hdr + HDR_BYTES) = R16(hdr + HDR_BYTES) - 4;
		}
		break;
	case 7:			/* GCMP */
	case 8:
		if ((R16(hdr + HDR_CONTROL) & FC_MORE_FRAGMENTS) || (R8(hdr + HDR_SEQ) & 0xF)) {
			R16(hdr + HDR_BYTES) = x->len - 8;
			x->len += 0x10;
		}
		/* fall through */
	case 4:			/* CCMP */
	case 5:
		R16(slot + RXP_PN) = R16(cur + CIH_PN_LOW);
		R32(slot + RXP_PN_HIGH) = R32(cur + CIH_PN_HIGH);
		key = R8(cur + CIH_KEY) >> 6;
		break;
	default:
		check = 0;
	}
	if (check)
		pn_check(x, key);
}

static inline void copy_addr(uint32_t d, uint32_t s)
{
	R16(d) = R16(s);
	R16(d + 2) = R16(s + 2);
	R16(d + 4) = R16(s + 4);
}

/* FORM_FRAME: what the hardware says of the frame (the first bytes of the RXF), then the frame with its 802.11 header, cut when it is longer than ROF_BYTES_MAX */
static inline void post_frame(struct rx *x)
{
	uint32_t q = x->q, rxi = R32(q + ROF_FRAME);
	int32_t tot = R16(x->hdr + HDR_BYTES) + RXF_BODY, ql = R16(q + ROF_BYTES_MAX);

	if (ql < tot) {
		R32(x->desc + RXD_CTRL) |= 0x80000000;
		tot = ql;
	}
	os_desc_post(rxi, x->buf, RXF_BYTES, 0, 0);
	os_desc_post(x->hdr, x->buf + RXF_BYTES, (uint16_t)(tot - RXF_BYTES), AT_RX_ENTRY_FREE, q);
}

/* FORM_ETHERNET: an Ethernet header is made in front of the body; which addresses are the destination and the source depends on the direction of the frame */
static inline void post_ethernet(struct rx *x)
{
	uint32_t q = x->q, rxi = R32(q + ROF_FRAME), h = x->cur - 0xE;
	int32_t tot, ql;

	switch ((R16(x->hdr + HDR_CONTROL) >> 8) & 3) {
	case 0:
		copy_addr(h, rxi + RXF_ADDR1);
		copy_addr(h + 6, rxi + RXF_ADDR2);
		break;
	case FC_TO_DS >> 8:
		copy_addr(h, rxi + RXF_ADDR3);
		copy_addr(h + 6, rxi + RXF_ADDR2);
		break;
	case FC_FROM_DS >> 8:
		copy_addr(h, rxi + RXF_ADDR1);
		copy_addr(h + 6, rxi + RXF_ADDR3);
		break;
	default:
		copy_addr(h, rxi + RXF_ADDR3);
		copy_addr(h + 6, rxi + RXF_ADDR4);
		break;
	}
	R16(h + 0xC) = __builtin_bswap16((uint16_t)x->len);
	{
		uint32_t a;

		for (a = h & ~0x1FU; a < h + 0xE; a += 0x20)
			dc_clean(a);
	}
	tot = x->len + 0xE;
	ql = R16(q + ROF_BYTES_MAX);
	if (ql < tot) {
		R32(x->desc + RXD_CTRL) |= 0x80000000;
		tot = ql;
	}
	os_desc_post(h, x->buf, (uint16_t)tot, AT_RX_ENTRY_FREE, q);
}

/* FORM_DELETED: the station is deleted: the frames that still wait in its windows are handed up, then the host is told and the number of the station is free */
static inline void post_deleted(struct rx *x)
{
	uint32_t q = x->q, sta = R32(q + ROF_STA);
	int32_t t;

	R32(STAT_DELETED) += 1;
	for (t = 0x10; t >= 0; t--) {
		uint32_t rec = R32(sta + STN_RXQ + t * 4), flags;

		if (!rec || !(R32(rec + RXQ_PARKED) | R32(rec + RXQ_PARKED + 4)))
			continue;
		flags = R8(rec + RXQ_FLAGS);
		if (!(flags & WINDOW_WAITS))
			continue;
		R8(rec + RXQ_FLAGS) = flags & ~WINDOW_WAITS;
		hand_up_below(rec, 64, 1, 0);
		if (R32(rec + RXQ_PN_MAP) | R32(rec + RXQ_PN_MAP + 4)) {
			pn_save(rec, R8(rec + RXQ_PN_KEY),
				slot_lowest_bit(rec, R32(rec + RXQ_PN_MAP), R32(rec + RXQ_PN_MAP + 4), R16(rec + RXQ_START) >> 4));
			store64_lo_first(rec + RXQ_PN_MAP, 0);
		}
	}
	R16(sta + STN_AID) = 0xFFFF;
	R8(sta + STN_NOTE_AGE) = 0;
	R8(sta + STN_FLAGS) = 0;
	os_desc_post(x->hdr, x->buf, HDR_SIZE, AT_RX_ENTRY_FREE, q);
}

/* an A-MSDU subframe is valid when it is long enough, fits the frame and the buffer, and its addresses match: the destination unless it is a
 * group address, the source always.  n: its size, header included */
static inline int amsdu_subframe(const struct rx *x, int32_t *n)
{
	uint32_t cur = x->cur, da = x->da, sa = x->sa;
	int32_t m;

	if (x->len < AMH_SIZE)
		return 0;
	dc_inval_range(cur, cur + AMH_SIZE);
	m = __builtin_bswap16(R16(cur + AMH_BYTES));		/* its header: the two addresses and the length */
	if (m < 8)
		return 0;
	m += AMH_SIZE;
	if (m > 0xA8C || x->len < m)
		return 0;
	if (da && (R16(da + 4) != R16(cur + AMH_DST_2) || R16(da + 2) != R16(cur + AMH_DST_1) || R16(da) != R16(cur + AMH_DST)) && !(R8(cur + AMH_DST) & 1))
		return 0;
	if (sa && (R16(sa + 4) != R16(cur + AMH_SRC_2) || R16(sa + 2) != R16(cur + AMH_SRC_1) || R16(sa) != R16(cur + AMH_SRC)))
		return 0;
	*n = m;
	return 1;
}

/* the next subframe needs a descriptor of its own, chained after the last one of the slot.  0 when the ring, the descriptors or the pool
 * are out */
static inline int amsdu_next_desc(struct rx *x)
{
	uint32_t nd;

	if ((int32_t)R32(PUSH_ROOM) < 0 || !(nd = R32(RO_DESC_FREE)) || !pool_take(nd, &x->buf))
		return 0;
	R32(RO_DESC_FREE) = R32(nd + RXD_OUT);
	R32(nd + RXD_OUT) = 0;
	R32(nd + RXD_TIME) = R32(x->desc + RXD_TIME);
	R32(nd + RXD_CTRL) = R32(x->q + ROF_CTRL);
	R32(x->desc + RXD_OUT) = nd;
	x->desc = nd;
	R32(x->slot + RXP_LAST) = nd;
	R16(x->slot + RXP_COUNT) = R16(x->slot + RXP_COUNT) + 1;
	return 1;
}

/* FORM_AMSDU: its subframes, one after the other, each with its own descriptor.  A wrong one ends the frame: the host gets the header and what is left of the body, 64 bytes at most,
 * with the reason.  When something runs out the place is kept (RO_SUSP) and the next call goes on from there (need_desc) */
static inline int post_amsdu(struct rx *x, int need_desc)
{
	for (;;) {
		int32_t n, adv;

		if (need_desc && !amsdu_next_desc(x)) {
			R32(RO_SUSP) = x->cur;
			R16(RO_SUSP_LEN) = x->len;
			R32(RO_SUSP_SA) = x->sa;
			R32(RO_SUSP_DA) = x->da;
			R32(RO_SUSP_SLOT) = x->slot;
			return RX_STOP;
		}
		need_desc = 1;
		if (!amsdu_subframe(x, &n)) {
			R32(x->desc + RXD_CTRL) = (R32(x->desc + RXD_CTRL) & ~0x1FU) | CASE_BAD_AMSDU;
			R16(x->hdr + HDR_BYTES) = x->len;
			dc_clean(x->hdr);
			os_desc_post(x->hdr, x->buf, HDR_SIZE, 0, x->q);
			if (x->len > 0x40) {
				R32(x->desc + RXD_CTRL) |= 0x80000000;
				x->len = 0x40;
			} else if (x->len <= 0) {
				break;
			}
			os_desc_post(x->cur, x->buf + HDR_SIZE, (uint16_t)x->len, AT_RX_ENTRY_FREE, x->q);
			return RX_FILE;
		}
		adv = (n + 3) & ~3;
		if ((int32_t)R16(x->q + ROF_BYTES_MAX) < n) {
			R32(x->desc + RXD_CTRL) |= 0x80000000;
			n = R16(x->q + ROF_BYTES_MAX);
		}
		os_desc_post(x->cur, x->buf, (uint16_t)n, 0, x->q);
		x->len -= adv;
		if (x->len <= 0 || R16(x->slot + RXP_COUNT) >= 0xFF)
			break;
		x->cur += adv;
	}
	R32(R32(PUSH_LAST) + COPY_CALL) = AT_RX_ENTRY_FREE;
	return RX_FILE;
}

/* the frame is finished and the host does not get it: the same as os_rx_entry_free, and its entry leaves RO_PENDING */
static inline void rx_drop(uint32_t q)
{
	uint32_t buf, rxi;

	R32(RO_PENDING) = R32(q + ROF_NEXT);
	if (R8(q + ROF_FORM) == FORM_DELETED)
		R32(DP_STATS) += 1;
	buf = R32(q + ROF_BUFFER);
	if (!buf) {
		R16(R32(q + ROF_CLEAR)) = R16(R32(q + ROF_FRAME) + RXF_BYTES) + 0x8000;
	} else {
		R32(q + ROF_BUFFER) = 0;
		if (R8(q + ROF_SPECIAL) == SPECIAL_BUFFER) {
			uint32_t len = R16(buf + ROB_CLEAR + HDR_BYTES), end = buf + ROB_CLEAR + HDR_SIZE + len;

			dc_inval_range(buf + ROB_CLEAR + 0x40, end);
			/* the callee is unknown: as in the stock it gets the buffer in r0, its own address in r1, the end of the range just
			 * invalidated in r2 and the length of the frame in r3 (set by hand: this file keeps r3 fixed) */
			{
				register uint32_t a0 asm("r0") = buf;
				register uint32_t a1 asm("r1") = R32(q + ROF_CALL);
				register uint32_t a2 asm("r2") = end;

				asm volatile("mov r3, %3\n\tblx %1"
					     : "+r"(a0), "+r"(a1), "+r"(a2)
					     : "r"(len)
					     : "r3", "r12", "lr", "memory", "cc");
			}
		} else {
			uint32_t irq;

			dc_inval_range(buf + ROB_CLEAR, buf + ROB_SIZE);
			irq = cpsr_read();
			cpsr_write_c(irq | 0xC0);
			R32(buf + ROB_NEXT) = R32(RO_BUF_FREE);
			R32(RO_BUF_FREE) = buf;
			cpsr_write_c(irq);
		}
	}
	R8(q + ROF_SPECIAL) = 0;
	rxi = R32(q + ROF_FRAME);
	R16(rxi + RXF_BYTES) = R16(rxi + RXF_BYTES) + 0x8000;
	R32(q + ROF_NEXT) = R32(RO_FRAME_FREE);
	R32(RO_FRAME_FREE) = q;
}

/* the frame is admitted: it takes a descriptor (RXD), an empty buffer of the host and its place in the window, and is copied in its form.  RX_STOP when there are none left */
static inline int rx_admit(struct rx *x)
{
	uint32_t q = x->q, hdr = x->hdr, rec = x->rec, desc = R32(RO_DESC_FREE);

	if (!desc || !pool_take(desc, &x->buf))
		return RX_STOP;
	R32(RO_DESC_FREE) = R32(desc + RXD_OUT);
	R32(desc + RXD_OUT) = 0;
	R32(desc + RXD_TIME) = R32(R32(q + ROF_FRAME) + RXF_TIME);
	R32(desc + RXD_CTRL) = R32(q + ROF_CTRL);
	R32(desc + RXD_WINDOW) = rec;
	x->desc = desc;
	x->slot = rec + RXQ_PLACES + ((R16(hdr + HDR_SEQ) >> 4) & 0x3F) * 16;
	R32(x->slot + RXP_FIRST) = desc;
	R32(x->slot + RXP_LAST) = desc;
	R16(x->slot + RXP_COUNT) = 1;
	x->len = R16(hdr + HDR_BYTES);
	x->cur = hdr + HDR_SIZE;
	if (R32(q + ROF_KEY)) {
		uint32_t cipher;

		if (R8(rec + RXQ_FLAGS) & WINDOW_CHECKS_PN)
			cipher_prep(x);
		cipher = R8(R32(q + ROF_KEY) + KEYR_CIPHER);
		x->cur += R8(CIPHER_HEADERS + cipher);
		x->len -= R8(TAB_SUB + cipher);
	}
	switch (R8(q + ROF_FORM)) {
	case FORM_FRAME:
		post_frame(x);
		break;
	case FORM_ETHERNET:
		post_ethernet(x);
		break;
	case FORM_AMSDU: {
		uint32_t m = (R16(hdr + HDR_CONTROL) >> 8) & 3;

		x->da = (m == 0 || m == FC_FROM_DS >> 8) ? hdr + HDR_ADDR1 : 0;
		x->sa = (m == 0 || m == FC_TO_DS >> 8) ? hdr + HDR_ADDR2 : 0;
		return post_amsdu(x, 0);
	}
	case FORM_DELETED:
		post_deleted(x);
		break;
	}
	return RX_FILE;
}

/* the first frame of RO_PENDING: the window of a block ack request moves; a frame that was already received is dropped (the same sequence number as the last one and the retry bit,
 * but for the rates of an A-MPDU, or its place taken in the window); the window moves up to a frame beyond it; then it is admitted */
static inline int rx_frame(struct rx *x)
{
	uint32_t q = x->q, hdr = R32(q + ROF_CLEAR), rec, format;

	x->hdr = hdr;
	if (R8(q + ROF_SPECIAL) == SPECIAL_BAR) {
		uint32_t bar = R32(R32(q + ROF_STA) + STN_RXQ + (R8(hdr + HDR_SIZE + BAQ_CONTROL + 1) >> 4) * 4);

		if (bar)
			bar_move_window(hdr, bar);
	}
	if (R8(q + ROF_FORM) == FORM_NOTHING)
		return RX_DROP;
	rec = R32(q + ROF_WINDOW);
	x->rec = rec;
	format = (R8(R32(q + ROF_FRAME) + RXF_FORMAT) >> 3) & 7;
	if ((format <= 1 || (format <= 3 && !(R8(R32(q + ROF_FRAME) + RXF_SIG_2) & 8))) &&
	    R16(rec + RXQ_LAST_SEQ) == R16(hdr + HDR_SEQ) && (R16(hdr + HDR_CONTROL) & FC_RETRY))
		return RX_DROP;
	R16(rec + RXQ_LAST_SEQ) = R16(hdr + HDR_SEQ);
	x->d = window_pos(hdr, rec);
	if (R8(rec + RXQ_FLAGS) & WINDOW_FOLLOWED) {
		if (x->d <= 0x3F) {
			uint64_t map = (uint64_t)R32(rec + RXQ_RECEIVED + 4) << 32 | R32(rec + RXQ_RECEIVED);
			uint64_t bit = os_lsl64(1, 0, 63 - x->d);

			if (bit & map)		/* already received */
				return RX_DROP;
		} else {
			if (window_make_room(hdr, rec, x->d))
				return RX_DROP;
			x->d = window_pos(hdr, rec);
		}
	}
	return rx_admit(x);
}

/* the frame is posted: the next one leaves the queue and the frame is handed up at once, or, in a session being reordered, parked on the
 * waiting list when a frame before it is missing; handing it up also hands up the parked frames that are now in order */
static inline void rx_file(struct rx *x, uint32_t next)
{
	uint32_t rec = x->rec, slot = x->slot, flags = R8(rec + RXQ_FLAGS), first;

	R32(RO_PENDING) = next;
	first = R32(slot + RXP_FIRST);
	if (flags & WINDOW_FOLLOWED) {
		uint64_t bit = os_lsl64(1, 0, 63 - x->d);
		uint64_t recv = ((uint64_t)R32(rec + RXQ_RECEIVED + 4) << 32 | R32(rec + RXQ_RECEIVED)) + bit;
		uint32_t lead;

		store64_lo_first(rec + RXQ_RECEIVED, recv);
		lead = clz64(~(uint32_t)recv, ~(uint32_t)(recv >> 32));
		if ((int32_t)x->d >= (int32_t)lead && (flags & WINDOW_WAITS)) {
			uint64_t map = ((uint64_t)R32(rec + RXQ_PARKED + 4) << 32 | R32(rec + RXQ_PARKED)) + bit;
			uint32_t tail = R32(RO_WAIT + RXD_PREV);

			R32(rec + RXQ_PARKED + 4) = (uint32_t)(map >> 32);
			R32(rec + RXQ_PARKED) = (uint32_t)map;
			R32(first + RXD_NEXT) = RO_WAIT;
			R32(first + RXD_PREV) = tail;
			R32(RO_WAIT + RXD_PREV) = first;
			R32(tail + RXD_NEXT) = first;
			return;
		}
		hand_up_below(rec, x->d, 0, 0);
		hand_up_slot(slot);
		hand_up_below(rec, lead, 0, 1);
		return;
	}
	hand_up_slot(slot);
}

/* stock 0x2B5A0: the frames of RO_PENDING go to the host: each is dropped, or takes a descriptor and an empty buffer of the host, is copied there in its form
 * (ROF_FORM), and joins the frames handed up (RO_OUT_FIRST) at once, or when the frames before it in its window have come. It stops when there is no place
 * left in the ring of the copies (PUSH_ROOM), no descriptor or no buffer; an A-MSDU stopped in the middle goes on at the next call (RO_SUSP). Returns
 * nothing: the stock leaves a leftover in r0. */
void os_ro_rx(void)
{
	struct rx x;
	uint32_t q = R32(RO_PENDING), cursor;
	int resume;

	if (!q || (int32_t)R32(PUSH_ROOM) < 0 || !R32(RO_DESC_FREE) || (int32_t)R32(R32(RO_POOL) + HBLK_COUNT) <= 0)
		return;
	cursor = R32(RO_SUSP);
	resume = cursor != 0;
	for (;;) {
		int r;

		x.q = q;
		if (resume) {
			x.hdr = R32(q + ROF_CLEAR);
			x.rec = R32(q + ROF_WINDOW);
			x.slot = R32(RO_SUSP_SLOT);
			x.sa = R32(RO_SUSP_SA);
			x.len = (int16_t)R16(RO_SUSP_LEN);
			x.da = R32(RO_SUSP_DA);
			x.desc = R32(x.slot + RXP_LAST);
			x.cur = cursor;
			R32(RO_SUSP) = 0;
			x.d = window_pos(x.hdr, x.rec);
			r = post_amsdu(&x, 1);
			resume = 0;
		} else {
			r = rx_frame(&x);
		}
		if (r == RX_STOP)
			return;
		if (r == RX_DROP) {
			rx_drop(q);
			q = R32(RO_PENDING);
		} else {
			q = R32(q + ROF_NEXT);
			rx_file(&x, q);
		}
		if (!q || (int32_t)R32(PUSH_ROOM) < 0)
			return;
	}
}
