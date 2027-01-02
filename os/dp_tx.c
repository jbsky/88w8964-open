/* dp_tx.c - data path, transmit side: packing, posting, completion */
#include "map.h"
#include "records.h"
#include "rules.h"
#include "firmware.h"
#include "host_txs.h"

/* ---- the copies between the memory of the host and ours: one posted (os_dp_post), those finished (os_dp_tx_done) */

typedef void (*dp_cb)(uint32_t);

/* stock 0x239F4 (a = from, b = to, c = bytes, d = function called at the end, e = its argument, on the stack): a copy from the memory of the host, posted to
 * the ring in use of the two. The descriptor behind the last one of the ring is filled, joins the list of the copies to finish (POST_FIRST), is cleaned from
 * the cache and given to the engine.
 * The ring pays c + 0x80 from POST_CREDIT; once that is used up the other ring takes over, with what was taken too much as its credit: both get the same
 * load. Returns POST_FREE. */
uint32_t os_dp_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	uint32_t k = R8(POST_RING);
	uint32_t ring = DP_STATE + 4 * k;
	uint32_t p = R32(R32(RING_WORD(ring, POST_RING_LAST_0)) + COPY_NEXT), n;
	int32_t v;

	R32(p + COPY_CALL) = d;
	R32(p + COPY_USER) = e;
	R32(p + COPY_CONTROL) = c | 0x10000;
	R32(p + COPY_FROM) = a;
	R32(p + COPY_TO) = b;
	n = R32(POST_COUNT) + 1;
	R32(POST_COUNT) = n;
	R32(p + COPY_NUMBER) = n;
	R32(p + COPY_LATER) = 0;
	if (R32(POST_FIRST) == 0)
		R32(POST_FIRST) = p;
	else
		R32(R32(POST_LAST) + COPY_LATER) = p;
	R32(POST_LAST) = p;
	dc_clean(p);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R32(R32(RING_WORD(ring, POST_REGS_0)) + COPY_REG_LAST) = p;
	R32(RING_WORD(ring, POST_RING_LAST_0)) = p;
	v = (int32_t)(R32(POST_CREDIT) - c - 0x80);
	R32(POST_CREDIT) = v;
	if (v <= 0) {
		R32(POST_CREDIT) = -v;
		R8(POST_RING) = k ^ 1;
	}
	n = R32(POST_FREE) - 1;
	R32(POST_FREE) = n;
	return n;
}

/* stock 0x254FC: the copies to the memory of the host that the engine has taken (REG_PUSH_TAKEN) since the last pass: each one gives its place back and its
 * function is called. PUSH_ACTIVE_TIME is the clock of the pass when there was one, or when none is under way. */
void os_dp_tx_done(void)
{
	uint32_t hw = R32(REG_PUSH_TAKEN);
	uint32_t p = R32(PUSH_TAKEN);
	uint32_t t = R32(TASK_CLOCK);

	if (hw == p) {
		if (R32(PUSH_LAST) == p)
			R32(PUSH_ACTIVE_TIME) = t;
		return;
	}
	R32(PUSH_ACTIVE_TIME) = t;
	do {
		dp_cb f;

		R32(PUSH_ROOM) = R32(PUSH_ROOM) + 1;
		p = R32(p + COPY_NEXT);
		f = (dp_cb)R32(p + COPY_CALL);
		if (f)
			f(R32(p + COPY_USER));
	} while (p != hw);
	R32(PUSH_TAKEN) = p;
}

/* ---- the frames that the next unit of a queue can take are copied to the packet memory */

uint32_t os_tx_copy_place(uint32_t len);
uint32_t os_tx_post(uint32_t f);
uint32_t os_tx_post1(uint32_t f);
uint32_t os_raw_frame_post(uint32_t f);
void os_tx_pack(uint32_t q, uint32_t lim, uint32_t credit, uint32_t maxn);
uint32_t os_scale(const uint32_t *p, uint32_t a, uint32_t sel);

/* stock 0x30A80 (f = the queue, a = the rate entry of the unit): packs the frames of the queue in slots (os_tx_pack), then posts the slots that the next unit
 * can take. Returns 0 when a slot found no buffer or no place, else 1.
 * - Nothing for a queue being emptied (TXQ_REAP 2 and above) or that has a control frame to send first (TXQ_CONTROL).
 * - The limits: n = TXQ_AMPDU_MAX slots of h = TXQ_MPDU_BYTES at most (0xFFF in an A-MPDU that is not VHT) and lim bytes in all, the least of
 *   TXQ_AMPDU_BYTES, n * h and what the rate sends in TX_DURATION_MAX; in an A-MPDU h stays within lim / 32 + 0x480. Twice as many slots and bytes when one
 *   unit is filled already.
 * - A queue without any aggregation whose station sleeps and is served (STN_SLEEP 2 or 3), with STN_AID 0 and TXQ_MODE bit 3 clear: n = the frames held, at
 *   most STN_SERVICE_LEFT, which becomes n when no other queue of the station has frames for this mode: the service period ends with them; at most 0x40, and
 *   TXQ_MORE says how many units follow the first.
 * - A slot packed and not finished gets a buffer and a place in the packet memory (os_tx_copy_place), then goes to os_tx_post (an A-MSDU), os_raw_frame_post (a frame
 *   with its 802.11 header) or os_tx_post1. When no buffer is free, the queues of TX_RECLAIM_FIRST leave that list one by one until one of them gave some
 *   back: those of the last slots posted beyond what their units need. */
uint32_t os_tx_fill_ring(uint32_t f, uint32_t a)
{
	uint32_t s, t, h, lim, n, c, e, b, r, o, q, st, k, m, fl, x, y;
	int32_t d;
	uint32_t ahead = a & 1;		/* for a unit that is not scheduled yet: fill_ahead() of os/tx_sched_pass.c */

	a &= ~1u;

	s = R8(f + TXQ_AMPDU_MAX);
	if (R8(f + TXQ_REAP) >= 2)
		return 1;
	if (R8(f + TXQ_CONTROL) != 0)
		return 1;
	t = R32(f + TXQ_STA);
	h = R16(f + TXQ_MPDU_BYTES);
	if (h >= 0x1000 && (R16(a + RTE_CODE) & 0xC000) != 0x8000 && s > 1)
		h = 0xFFF;
	if (s == R8(f + TXQ_AMSDU_MAX) && s == 1 && R16(t + STN_AID) == 0 && R8(t + STN_SLEEP) > 1 && (R8(f + TXQ_MODE) & 8) == 0) {
		lim = 0x100000;
		n = R8(f + TXQ_FRAMES);
		if (R8(t + STN_SERVICE_LEFT) <= n) {
			n = R8(t + STN_SERVICE_LEFT);
		} else if (R8(f + TXQ_LEVEL) == R8(t + STN_POLL_LEVEL - 2 + R8(t + STN_SLEEP))) {
			if (n != 0) {
				R8(t + STN_SERVICE_LEFT) = n;
			} else {
				R8(t + STN_SERVICE_LEFT) = 1;
				R8(f + TXQ_MORE) = 0;
				goto pack;
			}
		}
		if (n > 0x40) {
			n = 0x40;
			c = 0x3F;
		} else {
			c = n > 1 ? n - 1 : 0;
		}
		R8(f + TXQ_MORE) = c;
	} else {
		lim = unit_bytes(f);
		if (lim > s * h)
			lim = s * h;
		r = os_scale((const uint32_t *)(uintptr_t)a, R16(TX_DURATION_MAX), 0);
		if (lim > r)
			lim = r;
		x = lim;
		if (s != 1)
			x = (x >> 5) + 0x480;
		if (h > x)
			h = x & 0xFFFF;
		n = s;
		if (R8(f + TXQ_FILLED) == 1) {
			n = (s & 0x7F) << 1;
			lim <<= 1;
		}
		R8(f + TXQ_MORE) = 0;
	}
pack:
	os_tx_pack(f, h, lim, n);
	if (R8(f + TXQ_SLOT_COUNT) < n)
		n = R8(f + TXQ_SLOT_COUNT);
	k = R8(f + TXQ_POSTED);
	e = TXQ_SLOT(f, R8(f + TXQ_SLOT_HEAD) + k);
	if (!(R32(f + TXQ_POST_BYTES) < lim && k < n))
		return 1;
	for (;;) {
		if (R8(e + SLOT_STATE) != 3 && R8(e + SLOT_POST) == 1) {
			if (R32(f + TXQ_POST_BYTES) + R16(e + SLOT_BYTES) >= lim && R8(f + TXQ_POSTED) != 0)
				return 1;
			b = R32(TX_BUFFER_FREE);
			if (ahead && (b == 0 || R8(e + SLOT_CLOSED) == 3))	/* it takes no buffer from another queue, and leaves an A-MSDU open for the frames to come */
				return 1;
			if (b == 0) {
				fl = 0;
				for (q = R32(TX_RECLAIM_FIRST); q != 0; ) {
					st = R8(q + TXQ_AMPDU_MAX);
					m = R8(q + TXQ_MORE);
					d = (int32_t)(R8(q + TXQ_POSTED) - (st + m) * R8(q + TXQ_SCHEDULED));
					if (d > 0 && R8(q + TXQ_REAP) == 0) {
						o = TXQ_SLOT(q, R8(q + TXQ_POSTED) + R8(q + TXQ_SLOT_HEAD) - 1);
						/* the stock tests d - 1 < 0 here, which d > 0 rules out */
						for (x = d - 1; (int32_t)x >= 0; x--) {
							y = cpsr_read();
							cpsr_write_c(y | 0xC0);
							if (R8(o + SLOT_POST) == 2)
								R8(o + SLOT_POST) = 1;
							cpsr_write_c(y);
							if (R8(o + SLOT_POST) >= 2)
								break;
							if (R32(o + SLOT_BUFFER) != 0) {
								y = R32(o + SLOT_BUFFER);
								R32(o + SLOT_BUFFER) = 0;
								R32(y + TXB_NEXT) = R32(TX_BUFFER_FREE);
								fl = 1;
								R32(TX_BUFFER_FREE) = y;
								R32(q + TXQ_POST_BYTES) = R32(q + TXQ_POST_BYTES) - R16(o + SLOT_BYTES);
							}
							R8(q + TXQ_POSTED) = R8(q + TXQ_POSTED) - 1;
							o = R32(o + SLOT_PREV);
						}
					}
					x = R32(q + TXQ_RECLAIM_NEXT);
					R32(q + TXQ_RECLAIM_NEXT) = 1;
					R32(TX_RECLAIM_FIRST) = x;
					if (x != 0)
						R32(x + TXQ_RECLAIM_PREV) = 0;
					else
						R32(TX_RECLAIM_LAST) = x;
					if (fl != 0)
						break;
					q = R32(TX_RECLAIM_FIRST);
				}
				b = R32(TX_BUFFER_FREE);
				if (b == 0)
					return 0;
			}
			r = os_tx_copy_place(R16(e + SLOT_BYTES));
			R32(b + TXB_CLEAR) = r;
			if (r == 0)
				return 0;
			R32(e + SLOT_BUFFER) = b;
			R32(TX_BUFFER_FREE) = R32(b + TXB_NEXT);
			if (R8(e + SLOT_FRAMES) > 1)
				os_tx_post(e);
			else if (R8(e + SLOT_FLAGS) & 1)
				os_raw_frame_post(e);
			else
				os_tx_post1(e);
			R32(f + TXQ_POST_BYTES) = R32(f + TXQ_POST_BYTES) + R16(e + SLOT_BYTES);
			R32(f + TXQ_LAST_POST) = e;
		}
		k = (R8(f + TXQ_POSTED) + 1) & 0xFF;
		R8(f + TXQ_POSTED) = k;
		e = R32(e + SLOT_NEXT);
		if (!(k < n))
			return 1;
	}
}

/* ---- the frames of a queue are packed in slots */

#define TAB_HDR 0x487A9		/* bytes table, indexed by the cipher type: bytes of the header */

/* stock 0x2580C (q, lim, credit, maxn): the cells of the queue q that are in no slot (from TXQ_UNPACKED on) are put in slots, while it has less than maxn of
 * them and less than credit bytes in them. An MPDU has at most min(lim, TXQ_MPDU_BYTES) bytes, of which its header and its FCS take 0x1C, 2 more with QoS, 6
 * more with four addresses, and the header of its cipher.
 * The last slot is filled up first when it is still open (SLOT_CLOSED 3); it is closed for good (4) when it was given to the hardware or has another key. A
 * slot takes the next frame, then others up to TXQ_AMSDU_MAX as long as they fit (an A-MSDU: each frame behind a header of 14 bytes, on a multiple of 4). A
 * frame with its 802.11 header stays alone, without key. */
void os_tx_pack(uint32_t q, uint32_t lim, uint32_t credit, uint32_t maxn)
{
	uint32_t ip, cnt, bytes, t, hdr, ovh, e, len, n, x;
	int32_t s5;

	ip = R32(q + TXQ_UNPACKED);
	if (ip == 0)
		return;
	cnt = R8(q + TXQ_SLOT_COUNT);
	if (cnt > maxn)
		return;
	bytes = R32(q + TXQ_SLOT_BYTES);
	if (bytes >= credit)
		return;
	t = R32(q + TXQ_STA);
	ovh = R8(t + STN_QOS) ? 0x1E : 0x1C;
	if (R8(t + STN_TX_DS) == 3)
		ovh += 6;
	s5 = (int8_t)R8(t + STN_KEY);
	if (s5 < 0)
		hdr = 0;
	else
		hdr = R8(TAB_HDR + R8(R32(t + STN_TX_KEYS + 4 * s5) + KEYR_CIPHER));
	ovh += hdr;
	x = R16(q + TXQ_MPDU_BYTES);
	if (x < lim)
		lim = x;
	lim = (lim - ovh) & 0xFFFF;
	e = TXQ_SLOT(q, R8(q + TXQ_SLOT_HEAD) + cnt - 1);
	len = 0;
	if (cnt == 0)
		goto next;
	if (R8(e + SLOT_CLOSED) != 3 || R8(e + SLOT_STATE) > 2)
		goto next;
	if (R8(e + SLOT_STATE) != 0 || R8(e + SLOT_POST) != 1 || (int8_t)R8(e + SLOT_KEY) != s5) {
		R8(e + SLOT_CLOSED) = 4;
		goto next;
	}
	n = R16(e + SLOT_BYTES);
	bytes -= n;
	R32(q + TXQ_SLOT_BYTES) = bytes;
	R16(q + TXQ_SLOT_FRAMES) = R16(q + TXQ_SLOT_FRAMES) - R8(e + SLOT_FRAMES);
	len = (n - hdr) & 0xFFFF;
	if (R8(e + SLOT_FRAMES) == 1)
		len = (len + 0xE) & 0xFFFF;
	goto fill;
open:
	/* a new entry of the ring takes the head frame */
	if (ip == 0)
		goto done;
	e = R32(e + SLOT_NEXT);
	R8(e + SLOT_STATE) = 0;
	R32(e + SLOT_FIRST) = ip;
	R32(e + SLOT_LAST) = ip;
	R8(e + SLOT_POST) = 1;
	R8(e + SLOT_TRIES) = 0;
	R8(e + SLOT_FLAGS) = R8(ip + CELL_FLAGS);
	R8(e + SLOT_FRAMES) = 1;
	R8(q + TXQ_SLOT_COUNT) = R8(q + TXQ_SLOT_COUNT) + 1;
	n = R8(e + SLOT_FLAGS);
	if (n & 1) {
		/* flag 1: the frame stays alone in its entry (state 2) */
		R8(e + SLOT_KEY) = 0xFF;
		len = R16(ip + CELL_BYTES);
		R16(e + SLOT_BYTES) = len;
		R16(e + SLOT_WORDS) = (len + 0x11) >> 2;
		R8(e + SLOT_CLOSED) = 2;
		x = R32(q + TXQ_SLOT_BYTES);
		ip = R32(ip + CELL_NEXT);
		R32(q + TXQ_SLOT_BYTES) = len + x;
		R16(q + TXQ_SLOT_FRAMES) = R16(q + TXQ_SLOT_FRAMES) + 1;
		goto next;
	}
	R8(e + SLOT_KEY) = (uint8_t)s5;
	len = (R16(ip + CELL_BYTES) + 0xE) & 0xFFFF;
	ip = R32(ip + CELL_NEXT);
fill:
	for (;;) {
		n = R8(e + SLOT_FRAMES);
		if (n >= R8(q + TXQ_AMSDU_MAX)) {
			R8(e + SLOT_CLOSED) = 0;
		} else if (ip == 0) {
			R8(e + SLOT_CLOSED) = 3;
		} else if (R8(ip + CELL_FLAGS) & 1) {
			R8(e + SLOT_CLOSED) = 2;
		} else {
			x = (R16(ip + CELL_BYTES) + (((len + 3) & ~3u) + 0xE)) & 0xFFFF;
			if (x > lim) {
				R8(e + SLOT_CLOSED) = 1;
			} else {
				R32(e + SLOT_LAST) = ip;
				n++;
				R8(e + SLOT_FLAGS) = R8(ip + CELL_FLAGS) | R8(e + SLOT_FLAGS);
				len = x;
				R8(e + SLOT_FRAMES) = n;
				ip = R32(ip + CELL_NEXT);
				continue;
			}
		}
		break;
	}
	R16(e + SLOT_WORDS) = (len + 3) >> 2;
	if (n == 1)
		len = (len - 0xE) & 0xFFFF;
	x = (len + hdr) & 0xFFFF;
	R16(e + SLOT_BYTES) = x;
	R32(q + TXQ_SLOT_BYTES) = x + R32(q + TXQ_SLOT_BYTES);
	R16(q + TXQ_SLOT_FRAMES) = R16(q + TXQ_SLOT_FRAMES) + R8(e + SLOT_FRAMES);
next:
	if (R8(q + TXQ_SLOT_COUNT) >= maxn)
		goto done;
	if (R32(q + TXQ_SLOT_BYTES) < credit)
		goto open;
done:
	R32(q + TXQ_UNPACKED) = ip;
}

/* ---- the frames of a slot are copied from the memory of the host */

uint32_t os_tx_desc(uint32_t d);
uint32_t os_dp_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

/* stock 0x24580 (f = the slot): the only frame of the slot is copied behind the header that os_tx_desc writes; os_tx_desc_post goes on from there. Returns
 * POST_FREE. */
uint32_t os_tx_post1(uint32_t f)
{
	uint32_t b, r;

	R32(TX_REQUESTS_LEFT) = R32(TX_REQUESTS_LEFT) - 1;
	R8(f + SLOT_POST) = 3;
	b = R32(f + SLOT_FIRST);
	r = os_tx_desc(f);
	return os_dp_post(R32(b + CELL_DATA), r, R16(b + CELL_BYTES), AT_TX_DESC_POST, f);
}

/* stock 0x243C8 (f = the slot): the same for an A-MSDU, one copy for each frame: its addresses and its length (high byte first) are written in front of it,
 * the bytes that fill the last word are 0. The last copy calls os_tx_desc_post.
 * The two rings share the slot: POST_CREDIT is raised by i, half of what it lacks for the whole of it; once it is used up, the copies filled so far are given
 * to the engine and the other ring takes over with i as its credit. The result, what the stock leaves in r0, is read by nobody. */
uint32_t os_tx_post(uint32_t f)
{
	uint32_t q, k, b, p, n;
	int32_t i, l, v;

	R32(POST_FREE) = R32(POST_FREE) - R8(f + SLOT_FRAMES);
	R32(TX_REQUESTS_LEFT) = R32(TX_REQUESTS_LEFT) - 1;
	R8(f + SLOT_POST) = 3;
	q = os_tx_desc(f);
	i = (int32_t)(R16(f + SLOT_BYTES) + (R8(f + SLOT_FRAMES) << 7) - R32(POST_CREDIT)) >> 1;
	if (i > 0)
		R32(POST_CREDIT) = R32(POST_CREDIT) + i;
	else
		i = 0;
	k = R8(POST_RING);
	l = (int32_t)R8(f + SLOT_FRAMES) - 1;
	b = R32(f + SLOT_FIRST);
	p = R32(RING_WORD(DP_STATE + 4 * k, POST_RING_LAST_0));
	for (; l >= 0; l--, b = R32(b + CELL_NEXT)) {
		p = R32(p + COPY_NEXT);
		R32(q) = R32(b + CELL_ADDRS);
		R32(q + 4) = R32(b + CELL_ADDRS + 4);
		R32(q + 8) = R32(b + CELL_ADDRS + 8);
		n = R16(b + CELL_BYTES);
		R16(q + 0xC) = (uint16_t)((n >> 8) | (n << 8));
		R32(p + COPY_FROM) = R32(b + CELL_DATA);
		R32(p + COPY_TO) = q + 0xE;
		R32(p + COPY_CONTROL) = R16(b + CELL_BYTES) | 0x10000;
		q += (R16(b + CELL_BYTES) + 0x11) & ~3u;
		R32(q - 4) = 0;
		if (l == 0) {
			R32(p + COPY_USER) = f;
			R32(p + COPY_CALL) = AT_TX_DESC_POST;
			n = R32(POST_COUNT) + 1;
			R32(POST_COUNT) = n;
			R32(p + COPY_NUMBER) = n;
			R32(p + COPY_LATER) = 0;
			if (R32(POST_FIRST) == 0)
				R32(POST_FIRST) = p;
			else
				R32(R32(POST_LAST) + COPY_LATER) = p;
			R32(POST_LAST) = p;
		} else
			R32(p + COPY_NUMBER) = R32(POST_COUNT);
		dc_clean(p);
		v = (int32_t)(R32(POST_CREDIT) - R16(b + CELL_BYTES) - 0x80);
		R32(POST_CREDIT) = v;
		if (v <= 0) {
			barriers();
			R32(R32(RING_WORD(DP_STATE + 4 * k, POST_REGS_0)) + COPY_REG_LAST) = p;
			R32(RING_WORD(DP_STATE + 4 * k, POST_RING_LAST_0)) = p;
			k ^= 1;
			R32(POST_CREDIT) = i - R32(POST_CREDIT);
			R8(POST_RING) = k;
			if (l == 0)
				return q;
			p = R32(RING_WORD(DP_STATE + 4 * k, POST_RING_LAST_0));
			i = 0;
		}
	}
	R32(POST_CREDIT) = R32(POST_CREDIT) - i;
	barriers();
	R32(R32(RING_WORD(DP_STATE + 4 * k, POST_REGS_0)) + COPY_REG_LAST) = p;
	R32(RING_WORD(DP_STATE + 4 * k, POST_RING_LAST_0)) = p;
	return DP_STATE + 4 * k;
}

/* ---- the entries that the host adds to its rings (frames to send, empty buffers, off-channel requests) are copied here */

uint32_t os_list_pop(uint32_t l);

/* stock 0x25388: the new entries of the ring of the frames to send are copied in the free blocks from HOST_TX_BLOCK on, at most 0x20 in each. Those left
 * before the end of the ring go at once, whatever their number; otherwise fewer than 0x20 only go at the third pass in a row that finds them. The block keeps
 * their number, the index behind them and the clock; os_frames_post_batch goes on from there. */
void os_host_tx_pull(void)
{
	uint32_t b = R32(HOST_TX_BLOCK);
	uint32_t hw = R32(REG_TX_HEAD);
	uint32_t i = R32(HOST_TX_READ);
	int32_t n;

	if (R32(b + HBLK_COUNT) != 0)
		return;
	do {
		n = (int32_t)(hw - i);
		if (n == 0)
			return;
		if (n < 0) {
			n = (int32_t)(R32(HOST_TX_SIZE) - i);
			if (n > 0x20)
				n = 0x20;
		} else if (n >= 0x20) {
			n = 0x20;
		} else {
			uint8_t c = R8(HOST_TX_TRIES);

			R8(HOST_TX_TRIES) = c + 1;
			if (c < 2)
				return;
		}
		os_dp_post(R32(HOST_TX_RING) + (i << 5), b + HBLK_SIZE, ((uint32_t)n << 5) & 0xFFFF, AT_FRAMES_POST_BATCH, b);
		i += n;
		if (R32(HOST_TX_SIZE) == i)
			i = 0;
		R32(b + HBLK_COUNT) = n;
		R32(b + HBLK_INDEX) = i;
		R32(b + HBLK_TIME) = R32(CLOCK_US);
		b = R32(b + HBLK_NEXT);
		R32(HOST_TX_BLOCK) = b;
		R32(HOST_TX_READ) = i;
		R8(HOST_TX_TRIES) = 0;
	} while (R32(b + HBLK_COUNT) == 0);
}

/* stock 0x2D2A0: the same for the ring of the empty buffers, 8 bytes an entry; fewer than 0x20 only when the countdown HOST_RX_WAIT, 8 passes from the last
 * copy, is over and the block RO_POOL is empty. The number in the block is below 0 until they are here (os_host_rx_pulled). */
void os_host_rx_pull(void)
{
	uint8_t c = R8(HOST_RX_WAIT);
	uint32_t b = R32(HOST_RX_BLOCK);
	uint32_t i = R32(HOST_RX_READ);
	uint32_t hw;
	int32_t n;

	if (c != 0)
		R8(HOST_RX_WAIT) = c - 1;
	hw = R32(REG_RX_HEAD);
	if (R32(b + HBLK_COUNT) != 0)
		return;
	do {
		n = (int32_t)(hw - i);
		if (n == 0)
			return;
		if (n < 0) {
			n = (int32_t)(R32(HOST_RX_SIZE) - i);
			if (n > 0x20)
				n = 0x20;
		} else if (n >= 0x20) {
			n = 0x20;
		} else {
			if (R8(HOST_RX_WAIT) != 0)
				return;
			if (R32(R32(RO_POOL) + HBLK_COUNT) != 0)
				return;
		}
		os_dp_post(R32(HOST_RX_RING) + (i << 3), b + HBLK_SIZE, ((uint32_t)n << 3) & 0xFFFF, AT_HOST_RX_PULLED, b);
		i += n;
		if (R32(HOST_RX_SIZE) == i)
			i = 0;
		R32(b + HBLK_COUNT) = -(uint32_t)n;
		R32(b + HBLK_INDEX) = i;
		b = R32(b + HBLK_NEXT);
		R32(HOST_RX_BLOCK) = b;
		R32(HOST_RX_READ) = i;
		R8(HOST_RX_WAIT) = 8;
	} while (R32(b + HBLK_COUNT) == 0);
}

/* stock 0x3DE9C: a new request of the host for a visit is copied from its ring to a free record; os_visit_queued goes on from there. The index of the next one waits
 * in VRG_READ. */
void os_visit_pull(void)
{
	uint32_t k = R32(REG_OFFCHAN_TAIL);
	uint32_t n;

	if (R32(R32(OFFCHAN_SLOT) + VRG_ON) == 0)
		return;
	if (R32(REG_OFFCHAN_HEAD) == k)
		return;
	n = os_list_pop(OFFCHAN_FREE);
	if (n == 0)
		return;
	os_dp_post(R32(R32(OFFCHAN_SLOT) + VRG_REQUESTS) + 56 * k, n + VIS_FROM_HOST, 56, AT_VISIT_QUEUED, n);
	k++;
	if (k == 0x20)
		k = 0;
	R32(R32(OFFCHAN_SLOT) + VRG_READ) = k;
}

/* ---- 0xD480987C (the end of the copy of the multi-user report, the list handed to the ROM), the
 * end of the copy of the words given back to the host, 0x6888 (a new channel word noted, the two hooks 0x777C called) and 0x35A64 (a little-endian word of a
 * command stored in the buffer *(HOST_BLOB) and the buffer posted to DP) */

uint32_t os_chan_hook_empty(void);
uint32_t os_tx_quota_step(void);

/* stock 0xD480987C: the end of the copy of the report: MRP_IRQS gets the interrupts counted so far, they and the other counters of the multi-user task start
 * again, and the mutex that os_mu_report_send took is given back. */
uint32_t os_mu_report_sent(void)
{
	uint32_t h, c;

	R32(REG_HOST_IRQ) = 0x400000;
	h = R16(MU_IRQS);
	c = R32(MU_REPORT_BUF);
	R8(c + MRP_IRQS) = (uint8_t)h;
	R8(c + MRP_IRQS + 1) = (uint8_t)(h >> 8);
	R16(MU_IRQS) = 0;
	R32(MU_RING_INDEXES) = 0;
	R32(MU_RING_SEQUENCE) = 0;
	R32(MU_REPORTS_READ) = 0;
	R32(MU_LIMIT_HITS) = 0;
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}

/* stock 0x25568 (p = the block): the words given back for the frames sent are in the memory of the host: it is told our index of the ring, and interrupted
 * (OS_TX_STATUS; the stock lets it find them), COUNT_HOST_DONE grows by their number, and the block is free again. With more than TX_CELL_HIGH free cells
 * os_tx_quota_step runs and gives the result, else it is TX_CELL_COUNT. */
uint32_t os_host_txdone_sent(uint32_t p)
{
	uint32_t u, l;
	int64_t b;

	R32(REG_TXDONE_HEAD) = R32(p + HBLK_INDEX);
	R32(REG_HOST_IRQ) = TXDONE_IRQ;
	b = (int64_t)((uint64_t)R32(COUNT_HOST_DONE + 4) << 32 | R32(COUNT_HOST_DONE));
	b -= (int32_t)R32(p + HBLK_COUNT);
	R32(COUNT_HOST_DONE) = (uint32_t)b;
	R32(COUNT_HOST_DONE + 4) = (uint32_t)((uint64_t)b >> 32);
	R32(p + HBLK_COUNT) = 0;
	u = R32(TX_CELL_COUNT);
	l = R32(TX_CELL_HIGH);
	if (u > l)
		return os_tx_quota_step();
	return u;
}

/* stock 0x6888: the same for CFG_REGION_2 */
uint32_t os_cmd_region_2(uint32_t p)
{
	uint32_t h, o;

	if (R32(FLASH_LOCKED) != 0)
		return p;
	h = R16(p + 4);
	o = R16(CFG_REGION_2);
	if (o == h)
		return o;
	R16(CFG_REGION_2) = (uint16_t)h;
	os_chan_hook_empty();
	return os_chan_hook_empty();
}

/* stock 0x35A64: with HOST_BLOB, the word p + 8 of a command is the address, in the host, of 0x69C bytes that are copied behind it; 0x3F604 is called at the
 * end. Returns what the stock left in r0. */
uint32_t os_power_codes_pull(uint32_t p)
{
	uint32_t b = R32(HOST_BLOB);

	if (b == 0)
		return p;
	R32(b) = u32(p + 8);
	return os_dp_post(u32(p + 8), b + 4, 0x69C, AT_POWER_CODES_APPLY, b);
}
