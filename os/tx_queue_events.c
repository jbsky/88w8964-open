/* tx_queue_events.c - stock 88W8964 functions rewritten in C: the transmit queue of the scheduler block DP_STATE, which is told about a received
 * frame (a block ack) and acknowledges it.  The stock reads the r8 of its caller on several paths of 0x27A84: an argument here (miss). */
#include "map.h"
#include "records.h"
#include "rules.h"
#include "firmware.h"
#include "host_txs.h"

#define RETRY_BIT 0x800

uint32_t os_acnt_alloc(uint32_t n);
void os_ring_reap(uint32_t p);
uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n);
uint64_t os_lsr64(uint32_t lo, uint32_t hi, uint32_t n);

/* the frame f was sent by the station of the queue q (bit 0 of its address ignored) */
static inline int frame_from_queue(uint32_t q, uint32_t f)
{
	uint32_t a = R32(q + TXQ_STA);

	return R16(a + STN_ADDR_2) == R16(f + RXF_ADDR2_2) && R16(a + STN_ADDR_1) == R16(f + RXF_ADDR2_1) && R16(a + STN_ADDR) == (R16(f + RXF_ADDR2) & ~1u);
}

/* the frame f was sent to the address at e: it answers a frame of this sender */
static inline __attribute__((always_inline)) int addr_is(uint32_t e, uint32_t f)
{
	return R16(e + 4) == R16(f + RXF_ADDR1_2) && R16(e + 2) == R16(f + RXF_ADDR1_1) && R16(e) == R16(f + RXF_ADDR1);
}

void os_unit_answered(uint32_t f, uint32_t miss);

/* one more in the 64-bit counter at a */
static inline void counter_add(uint32_t a, uint32_t n)
{
	uint32_t lo = R32(a), hi = R32(a + 4), sum = lo + n;

	R32(a) = sum;
	R32(a + 4) = hi + (sum < lo);
}

/* what the host gets of a block ack, or of none (ACA) */
static inline uint32_t report_new(uint32_t none, uint32_t failed, uint32_t mpdus, uint32_t rec, uint32_t mu)
{
	uint32_t b = os_acnt_alloc(ACA_SIZE / 4);

	R16(b + ACA_CODE) = 11;
	R8(b + ACA_NONE) = none;
	R8(b + ACA_FAILED) = failed;
	R8(b + ACA_MPDUS) = mpdus;
	R16(b + ACA_STATION) = R16(rec + RCT_STATION);
	R8(b + ACA_MU) = mu;
	return b;
}

/* the map of the block ack f lined up on the slot chain of q: the number of slots to look at (the used ones, at most the queue's limit), the first slot
 * and the map shifted so that bit 0 is that slot's; 0 when the sequence number of the first slot is a window of 64 or more away from the frame's start */
static inline int ack_window(uint32_t q, uint32_t f, uint32_t *seen, uint32_t *node, uint32_t *lo, uint32_t *hi)
{
	uint32_t start = R16(f + RXF_BA_SEQ), cap;
	uint32_t n = R8(q + TXQ_SLOT_HEAD) + R8(q + TXQ_SLOT_COUNT) - R8(q + TXQ_AIR_HEAD);
	uint64_t m;
	int32_t d;

	*lo = R32(f + RXF_BA_MAP);
	*hi = R32(f + RXF_BA_MAP + 4);
	*node = TXQ_SLOT(q, R8(q + TXQ_AIR_HEAD));
	*seen = n & 0xFF;
	if (*seen == 0)
		return 1;
	d = (int16_t)(R16(*node + SLOT_SEQ) - start) >> 4;
	if (d >= 0) {
		if (d >= 0x40)
			return 0;
		m = os_lsr64(*lo, *hi, d);
	} else {
		if (d <= -0x40)
			return 0;
		m = os_lsl64(*lo, *hi, -d);
	}
	*lo = (uint32_t)m;
	*hi = (uint32_t)(m >> 32);
	cap = R8(q + TXQ_AIR_SLOTS);
	if ((int32_t)cap < (int32_t)*seen)
		*seen = cap;
	return 1;
}

/* stock 0x27A84: the unit on the air whose block ack is awaited (QUEUE_CURRENT) got an answer, or none: f = 0 or 1 no frame came (0: nothing is done for a MU
 * transmission; 1: its next unit is awaited), else a frame, a block ack or not. For a MU transmission, the units answer one after the other. When the frame
 * is the block ack of the queue and its window fits, the slots marked in its map are finished (SLOT_STATE 3), the others are to be sent again; the accounting
 * record (ACA) and the note of the unit get their number. Otherwise a missing answer is counted and reported. Last, a queue with no descriptor left on the
 * air ends its unit (os_ring_reap). Returns nothing (no caller reads r0). miss: its low byte is the number of MPDUs of the report when the unit has no note
 * (the stock takes the r8 of its caller). */
void os_unit_answered(uint32_t f, uint32_t miss)
{
	uint32_t q = R32(QUEUE_CURRENT), tab, rec, mu, i, cand, owner, peer;
	uint32_t seen, count = miss, lo, hi, node, is_mu = 0;
	int found = 0;

	R32(REG_IRQ_MASK_A) = 0x9C08A882;
	tab = R32(RATE_RECORDS);
	if (R8(q + TXQ_AIR_FLAGS) & 0x20) {
		is_mu = 1;
		if (f == 0)
			return;
		mu = R32(q + TXQ_MU_UNIT);
		rec = RCT_IN(tab, R16(R32(q + TXQ_STA) + STN_NUMBER)) + RCT_SIZE;
		i = R8(mu + MUX_ANSWERED);
		if (f == 1) {
			for (;;) {
				if (i >= 3)
					return;
				cand = R32(mu + MUX_QUEUES + 4 * i);
				i++;
				if (cand != 0 && R32(cand + TXQ_HWQ) != 0)
					break;
			}
			R8(mu + MUX_ANSWERED) = i;
			R32(rec + RCT_SILENT) = R32(rec + RCT_SILENT) + 1;
			q = cand;
			owner = R32(q + TXQ_NOTE);
			if (owner != 0)
				count = R8(owner + NOTE_MPDUS);
		} else {
			if (R8(f + RXF_CONTROL) != FC_BLOCK_ACK)
				return;
			for (;;) {
				if (i >= 3)
					return;
				cand = R32(mu + MUX_QUEUES + 4 * i);
				i++;
				if (cand != 0 && frame_from_queue(cand, f))
					break;
			}
			q = cand;
			if (R32(q + TXQ_HWQ) == 0)
				return;
			found = 1;
		}
	} else {
		R32(QUEUE_CURRENT) = 0;
		rec = RCT_IN(tab, R16(R32(q + TXQ_STA) + STN_NUMBER));
		if (f > 1 && R8(f + RXF_CONTROL) == FC_BLOCK_ACK && frame_from_queue(q, f)) {
			found = 1;
		} else {
			R32(rec + RCT_SILENT) = R32(rec + RCT_SILENT) + 1;
			owner = R32(q + TXQ_NOTE);
			if (owner != 0) {
				count = R8(owner + NOTE_MPDUS);
				if (RULE_ON(RULE_SIL1))
					R8(owner + NOTE_FAILED) = NOTE_SILENT;
			}
		}
	}

	/* the frame comes from the station of the queue: is it the block ack of its priority? */
	if (found) {
		found = 0;
		peer = R32(q + TXQ_BSS);
		if (R16(f + RXF_BYTES) >= 0x8C && R16(peer + BSS_ADDR_2) == R16(f + RXF_ADDR1_2) && R16(peer + BSS_ADDR_1) == R16(f + RXF_ADDR1_1) && R16(peer + BSS_ADDR) == R16(f + RXF_ADDR1) &&
		    (R16(f + RXF_BA_CONTROL) & ~0xFF9u) == 4 + (R8(q + TXQ_TID) << 12) && (R16(f + RXF_BA_SEQ) & 0xF) == 0)
			found = 1;
	}

	if (found && ack_window(q, f, &seen, &node, &lo, &hi)) {
		count = 0;
		for (i = 1; i < seen + 1; i++) {
			if (R8(node + SLOT_STATE) == 2) {
				if (lo & 1) {
					R8(node + SLOT_STATE) = 3;
					R8(node + SLOT_FLAGS) |= SLOT_ACKED;
					R8(node + SLOT_TRIES)--;	/* this one, counted when it went, did not fail */
				} else {
					count++;
				}
			}
			node = R32(node + SLOT_NEXT);
			lo = lo >> 1 | hi << 31;
			hi >>= 1;
		}
		if (is_mu)
			R32(rec + RCT_SILENT) = seen == count ? R32(rec + RCT_SILENT) + 1 : 0;
		else
			R32(rec + RCT_SILENT) = 0;
		(void)report_new(0, count & 0xFF, seen, rec, is_mu);
		counter_add(COUNT_FAILED, count);
		R16(q + TXQ_AIR_FLAGS) = R16(q + TXQ_AIR_FLAGS) | 0x100;
		owner = R32(q + TXQ_NOTE);
		if (owner != 0) {
			R8(owner + NOTE_FAILED) = count & 0xFF;
			R8(owner + NOTE_RSSI) = -(R8(f + RXF_RSSI) + 5);
			if (is_mu)
				R8(owner + NOTE_MU_FAILED) = count & 0xFF;
		}
	} else {
		counter_add(COUNT_NO_ANSWER, 1);
		(void)report_new(1, 0, count, rec, is_mu);
	}
	if (R8(q + TXQ_AIR_LEFT) == 0)
		os_ring_reap(q);
}

/* ------------------------------------------------------------------ 0x27EB4 */

/* a 64-bit counter at a goes up by one, written high word first */
static inline void counter_inc_hi_first(uint32_t a)
{
	uint32_t lo = R32(a), hi = R32(a + 4);

	R32(a + 4) = hi + (lo + 1 == 0);
	R32(a) = lo + 1;
}

/* stock 0x27EB4: takes the events the hardware has queued in the ring (from the read position SCH + 0x18 up to the position in the MMIO word REG_EV_RING_WRITE;
 * a null entry wraps to SCH + 0x14) and applies each to its request (word +0x60 of the event, byte 0x18 = 5, else it is counted as an error) and to the queue
 * of that request, marking the queue's flags, counting what was sent and freeing the request when it was the queue's current one.  When the queue changes
 * from one event to the next, the previous one is wound up (0x27A84 or 0x32624).  At the end the queue in hand is wound up the same way and the interrupt
 * word REG_IRQ_MASK_A is written, 0x9C082882 when the queue is waiting for the end of its burst (flags 0x410 and bit 2 of arg clear), else 0x9C08A882.
 * Returns nothing (no caller reads r0). */
void os_txq_events(uint32_t arg)
{
	uint32_t end = R32(REG_EV_RING_WRITE), rd = R32(EV_RING_READ), cur = R32(QUEUE_CURRENT), marked = 0, ev, req, qn, fl, fr, a, w, val = 0x9C08A882;

	while (rd != end) {
		ev = R32(rd);
		rd += 4;
		if (ev == 0) {
			rd = R32(EV_RING_START);
			continue;
		}
		req = R32(ev + MACD_SLOT);
		if (req == 0 || R8(req + SLOT_POST) != 5) {
			R32(STAT_EVENT_BAD) = R32(STAT_EVENT_BAD) + 1;
			R32(EVENTS_LEFT_A) = R32(EVENTS_LEFT_A) | 0x80000;
			R32(REG_INTR_SOFT) = 2;
			continue;
		}
		R32(ev + MACD_SLOT) = 0;
		qn = R32(req + SLOT_TXQ);
		if (cur != qn) {
			if (cur != 0 && !(R8(cur + TXQ_AIR_FLAGS) & 0x20)) {
				if (R32(QUEUE_CURRENT) == cur)
					os_unit_answered(0, qn);
				else if (R8(cur + TXQ_AIR_LEFT) == 0)
					os_ring_reap(cur);
			}
			cur = qn;
			marked = 0;
		}
		R8(req + SLOT_POST) = 2;
		fl = R16(cur + TXQ_AIR_FLAGS);
		if (fl & 1) {
			if (R8(ev + MACD_RESULT + 1) != 0) {
				R16(cur + TXQ_AIR_FLAGS) = 0x201 ^ fl;
				fr = R32(RX_LAST_OWN);
				if (fr != 0 && R32(ev + MACD_TIME) - R32(fr + RXF_TIME) < 0x10) {
					if (addr_is(R32(R32(req + SLOT_BUFFER) + TXB_FRAME) + HDR_ADDR2, fr)) {
						w = R32(cur + TXQ_NOTE);
						R32(RX_LAST_OWN) = 0;
						if (w != 0)
							R8(w + NOTE_RSSI) = -(R8(fr + RXF_RSSI) + 5);
						a = R32(R32(req + SLOT_BUFFER) + TXB_FRAME);
						R16(fr + RXF_ADDR2) = R16(a + HDR_ADDR1);
						R16(fr + RXF_ADDR2_1) = R16(a + HDR_ADDR1_1);
						R16(fr + RXF_ADDR2_2) = R16(a + HDR_ADDR1_2);
					}
				}
			} else {
				R16(cur + TXQ_AIR_FLAGS) = fl ^ 1;
			}
			if ((R16(cur + TXQ_AIR_FLAGS) & 0x400) && R8(ev + MACD_RESULT) == 0) {
				R8(req + SLOT_TRIES) = R8(req + SLOT_TRIES) + 1;
				R64(COUNT_FAILED) = R64(COUNT_FAILED) + 1;
				R16(cur + TXQ_AIR_FLAGS) = R16(cur + TXQ_AIR_FLAGS) | 0x40;
			}
		}
		if (R8(ev + MACD_RESULT + 1) != 0) {
			if (R8(req + SLOT_STATE) < 2) {
				a = R32(R32(req + SLOT_BUFFER) + TXB_FRAME);
				fl = R16(a + HDR_CONTROL) | RETRY_BIT;
				R8(req + SLOT_STATE) = 2;
				R16(a + HDR_CONTROL) = fl;
			}
			if (!marked) {
				fl = R16(cur + TXQ_AIR_FLAGS) | 0x10;
				marked = 1;
				R16(cur + TXQ_AIR_FLAGS) = fl;
				if (fl & 0x400)
					R32(QUEUE_CURRENT) = cur;
			}
		} else {
			fl = R16(cur + TXQ_AIR_FLAGS);
			if (fl & 0x10)
				R16(cur + TXQ_AIR_FLAGS) = fl | 0x80;
		}
		if (R8(ev + MACD_RESULT + 2) & 1) {
			R8(req + SLOT_TRIES) = R8(req + SLOT_TRIES) + 1;
			counter_inc_hi_first(COUNT_FAILED);
			w = R32(cur + TXQ_NOTE);
			if (w != 0)
				R8(w + NOTE_FAILED) = R8(w + NOTE_FAILED) + 1;
		} else if (R16(cur + TXQ_AIR_FLAGS) & 0x400) {
			R8(req + SLOT_TRIES) = R8(req + SLOT_TRIES) + 1;
		} else {
			R8(req + SLOT_STATE) = 3;
			R8(req + SLOT_FLAGS) |= SLOT_ACKED;
			R16(cur + TXQ_AIR_FLAGS) = R16(cur + TXQ_AIR_FLAGS) | 0x100;
			R32(RCT_OF(R16(R32(cur + TXQ_STA) + STN_NUMBER)) + RCT_SILENT) = 0;
			if (!(R8(cur + TXQ_AIR_FLAGS) & 8) && R32(cur + TXQ_PKT) != req) {
				R32(TX_ON_AIR) = req;
				R32(TX_ON_AIR_OWNER) = R32(cur + TXQ_NOTE);
				R32(R32(req + SLOT_FIRST) + CELL_SENT) = R32(ev + MACD_TIME);
			}
		}
		R8(cur + TXQ_AIR_LEFT) = R8(cur + TXQ_AIR_LEFT) - 1;
		if (R32(cur + TXQ_PKT) == req) {
			if (R8(R32(R32(req + SLOT_BUFFER) + TXB_FRAME) + HDR_CONTROL) == FC_BAR && R8(req + SLOT_STATE) == 3) {
				R8(cur + TXQ_BAR_TRIES) = 0;
				R8(cur + TXQ_CONTROL) = R8(cur + TXQ_CONTROL) & ~0x80;
			}
			R32(cur + TXQ_PKT) = 0;
			R32(req + SLOT_NEXT) = R32(PKT_FREE);
			R32(PKT_FREE) = req;
		}
		R32(ev + MACD_RESULT) = 1;
	}
	R32(EV_RING_READ) = rd;
	if (cur != 0) {
		if (R8(cur + TXQ_AIR_LEFT) != 0) {
			if ((R16(cur + TXQ_AIR_FLAGS) & 0x490) == 0x410 && !(arg & 4) && marked)
				val = 0x9C082882;
		} else if (R32(QUEUE_CURRENT) != cur) {
			os_ring_reap(cur);
		}
	}
	R32(REG_IRQ_MASK_A) = val;
}

/* ------------------------------------------------------------------ 0x2ADA0 */

/* invalidates the data cache line of the address p */
static inline void dcache_inval(uint32_t p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c6, 1" : : "r"(p) : "memory");
}

/* stock 0x2ADA0: the interrupt of the received frames. For each frame that the hardware has finished:
 * - its descriptor and its header must agree (the mark 0xBEEFDCBA that the hardware leaves in RXF_STAMP, the address, the length), else its first block is
 *   marked to be skipped (RXF_MARKS); RXF_STAMP then takes the stamp in force;
 * - when the unit on the air waits for an answer, it is this frame (os_unit_answered);
 * - an ACK for the frame sent last (TX_ON_AIR): the host gets its time and its level, and it takes the address of who sent it, which an ACK does not carry; a
 *   CTS to us is kept in RX_LAST_OWN, for the frame that goes with it (os_txq_events).
 * Then the blocks that os_rx_task and the cipher unit have finished with (bit 15 of RXF_BYTES) are given to the hardware again, unless fewer than 64 places
 * of its ring are free. A frame takes RXF_SPAN bytes; it does not wrap at the end of the memory, the last block is followed by room for the largest one. */
void os_rx_poll(void)
{
	uint32_t idx = R16(RX_READ), end = 0xFFFFE3FFu & (R32(REG_RX_RING_SIZE) >> 19), ring = R32(RX_RING), buf = R32(RX_CURRENT);
	uint32_t bufend = R32(RX_BUF_END), lim = (idx & 0x200) + 0x200, desc = ring + ((idx & 0x1FF) << 3), last = 0;
	uint32_t w, len, n, p, kind, s, x, d, rd, ip, blk, stop, free_blk, scan, next, a, hv, owner, wrap;

	while (idx != end) {
		for (p = buf & ~0x1Fu; p < buf + 0xA0; p += 0x20)
			dcache_inval(p);
		w = R32(desc);
		__asm__ volatile("dsb sy" : : : "memory");
		__asm__ volatile("dmb sy" : : : "memory");
		last = 0;
		len = (w >> 4) & 0xFFFF;
		if ((w & 0x80200000) != 0x200000 || R32(buf + RXF_STAMP) != 0xBEEFDCBA || R32(desc + 4) != buf || R16(buf + RXF_BYTES) != len || len < RXF_BODY) {
			kind = 0;
		} else {
			R32(buf + RXF_STAMP) = R32(RX_STAMP);
			if (len > 0x3000) {
				R32(RX_BAD_COUNT) = R32(RX_BAD_COUNT) + 1;
				kind = 0;
			} else if (w & 1) {
				if (R8(buf + RXF_FORMAT) & 0x40) {
					if (R32(QUEUE_CURRENT) != 0)
						os_unit_answered(buf, lim);
					kind = (R16(buf + RXF_CONTROL) & 0xEF) == FC_CTS ? 1 : 2;	/* a CTS or an ACK */
				} else {
					kind = 0;
				}
			} else {
				kind = (R8(buf + RXF_FORMAT) & 0x40) ? 0 : 2;
			}
		}
		if (kind == 0) {
			R16(buf + RXF_MARKS) = 1;
			len = RXF_BODY;
		} else if (kind == 1) {
			R8(buf + RXF_ADDR2) = 0xFF;
			if ((R16(buf + RXF_CONTROL) & 0xFF) == FC_ACK) {
				s = R32(TX_ON_AIR);
				if (s != 0) {
					x = R32(s + SLOT_FIRST);
					blk = R32(buf + RXF_TIME);
					d = blk - R32(x + CELL_SENT);
					if (d < 0x4E20 && addr_is(R32(R32(s + SLOT_BUFFER) + TXB_FRAME) + HDR_ADDR2, buf)) {
						R32(x + CELL_ANSWERED) = blk;
						R32(R32(s + SLOT_FIRST) + CELL_DATA) = 0;
						owner = R32(TX_ON_AIR_OWNER);
						R32(TX_ON_AIR) = 0;
						if (owner != 0)
							R8(owner + NOTE_RSSI) = -(R8(buf + RXF_RSSI) + 5);
						a = R32(R32(s + SLOT_BUFFER) + TXB_FRAME);
						R16(buf + RXF_ADDR2) = R16(a + HDR_ADDR1);
						R16(buf + RXF_ADDR2_1) = R16(a + HDR_ADDR1_1);
						R16(buf + RXF_ADDR2_2) = R16(a + HDR_ADDR1_2);
					}
				}
			} else if ((R16(OWN_ADDR_2) & R16(DP_STATE)) == (R16(DP_STATE) & R16(buf + RXF_ADDR1_2)) && R16(OWN_ADDR_1) == R16(buf + RXF_ADDR1_1) &&
				   (R16(OWN_ADDR) & ~2u) == (R16(buf + RXF_ADDR1) & ~2u)) {
				last = buf;
			} else if (os_rx_for_interface(buf)) {
				last = buf;
			}
		}
		/* the frame's blocks */
		n = len + RXF_SIZE - 1;
		R16(buf + RXF_BYTES) = len - RXF_BODY;
		buf += n & 0x7C00;
		n >>= 10;
		if (buf > bufend) {
			d = buf - bufend;
			buf = R32(RX_BUF_START);
			n = n - ((int32_t)(d + ((uint32_t)((int32_t)d >> 31) >> 22)) >> 10) + 1;
		}
		idx += n;
		desc += n << 3;
		if (idx >= lim) {
			idx = (idx - 0x200) ^ 0x200;
			desc -= 0x1000;
			lim = (idx & 0x200) + 0x200;
		}
	}
	p = R32(QUEUE_CURRENT);
	R32(RX_CURRENT) = buf;
	R32(RX_LAST_OWN) = last;
	R16(RX_READ) = idx;
	if (p != 0)
		os_unit_answered(0, lim);

	/* hand the blocks back to the hardware */
	rd = R16(RX_REFILL);
	ip = R16(RX_READ) ^ 0x200;
	if ((rd ^ ip) & 0x200) {
		ip = (rd & 0x200) + 0x200;
	} else if (ip - rd < 0x40) {
		return;
	}
	scan = R32(RX_SCAN);
	free_blk = R32(RX_FREE_FRAME);
	bufend = R32(RX_BUF_END);
	while (free_blk != scan) {
		hv = R16(scan + RXF_BYTES);
		if (!(hv & 0x8000))
			break;
		dcache_inval(scan);
		dcache_inval(scan + RXF_BYTES);
		scan += RXF_SPAN(hv);
		if (scan > bufend)
			scan = R32(RX_BUF_START);
	}
	R32(RX_SCAN) = scan;
	stop = R32(RX_BUF_START) != scan ? scan - RXF_SIZE : bufend;
	next = R32(RX_NEXT);
	desc = R32(RX_RING) + ((rd & 0x1FF) << 3);
	if (next != stop) {
		for (;;) {
			wrap = next == bufend;
			R32(desc + 4) = next;
			rd++;
			if (wrap) {
				next = R32(RX_BUF_START);
				R32(desc) = 0x80030000;
			} else {
				R32(desc) = 0x80004000;
				next += RXF_SIZE;
			}
			desc += 8;
			if (rd == ip) {
				if (rd << 23 != 0)
					break;
				rd = (rd - 0x200) ^ 0x200;
				ip = R16(RX_READ) ^ 0x200;
				if (rd == ip)
					break;
				desc -= 0x1000;
			}
			if (next == stop)
				break;
		}
	}
	R32(RX_NEXT) = next;
	R16(RX_REFILL) = rd;
	R32(REG_RX_POSTED) = rd << 3;
}
