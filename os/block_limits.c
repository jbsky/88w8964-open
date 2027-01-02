/* block_limits.c - how many frames, bytes and microseconds a transmit unit (an A-MPDU) may hold */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ------------------------------------------------------------------ 0x335C8 */
/* stock 0x335C8 (a node of the station table: byte +0x1E / +0x1F select the header size 0x1C / 0x1E (+6), the four rows
 * of 0x40 bytes at +0x60 + n * 0x20A0, ...).  Called as (p, q, f, v): the byte v is stored at p + f + 0x28 when f <= 1;
 * when q is already the word +0x54 (f = 0) / +0x58 (f != 0) of p nothing else happens (returns q).  Otherwise, when the
 * word +0xC is set, the limit of every one of the eight blocks (+0x60 + 0x20A0 * k) that holds a first word is computed
 * from the scale of q (os_scale(q, 0x156C, 0) - 7 when the first byte of q has a bit of 3, 0xFFF otherwise; the second
 * limit is 0xFFF unless bit 1 is set) minus the header size, and the entries of its ring (count = byte +0x58 + +0x57 - +0x55,
 * first = +0x55 & 0x7F, 0x40 bytes apart from +0xA0) whose halfword +0x1C exceeds the limit are marked 3 (byte +0x23, IRQs
 * masked) when they were not, the block's word +0x18 growing by their byte +0x19.  A block with a marked entry is put on the
 * list TX_REAP_LIST (byte +0x10 = 1), else a block with no byte +0x10 and word +0x6C = 1 is reset.  Finally q is stored in
 * +0x54 / +0x58.  Returns f. */
uint32_t os_queues_limit(uint32_t p, uint32_t q, uint32_t f, uint32_t v)
{
	uint32_t a, b, hdr, r5, blk, lim, x, cnt, node, ch, o, k, w;

	if (f <= 1)
		R8(p + f + STN_RATE_ENTRY) = (uint8_t)v;
	if (f == 0) {
		if (R32(p + STN_RATE) == q)
			return q;
	} else if (R32(p + STN_MU_RATE) == q) {
		return q;
	}
	if (R32(p + STN_FRAMES) == 0)
		goto done;
	hdr = 0x1C;
	if (R8(p + STN_QOS) != 0)
		hdr = 0x1E;
	if (R8(p + STN_TX_DS) == 3)
		hdr += 6;
	if ((R8(q + RTE_WORD) & 3) == 0) {
		a = 0xFFF;
		b = 0xFFF;
	} else {
		a = os_scale((const uint32_t *)(uintptr_t)q, 0x156C, 0) - 7;
		b = (R8(q + RTE_WORD) & 2) ? a : 0xFFF;
	}
	r5 = R32(p + STN_QUEUES);
	for (k = 0; k < 8; k++, r5 += TXQ_SIZE) {
		if (R32(r5 + TXQ_FRAMES) == 0)
			continue;
		blk = r5;
		w = R8(blk + TXQ_AMPDU_MAX);
		lim = (w <= 1 ? a : b) - hdr;
		x = R8(blk + TXQ_AIR_HEAD);
		cnt = (R8(blk + TXQ_SLOT_COUNT) + R8(blk + TXQ_SLOT_HEAD) - x) & 0xFF;
		node = TXQ_SLOT(blk, x);
		ch = 0;
		for (w = 0; w < cnt; w++) {
			if (R16(node + SLOT_BYTES) > lim) {
				o = cpsr_read();
				cpsr_write_c(o | 0xC0);
				if (R8(node + SLOT_STATE) != 3) {
					x = R32(blk + TXQ_LOST);
					R32(blk + TXQ_LOST) = x + R8(node + SLOT_FRAMES);
					ch++;
					R8(node + SLOT_STATE) = 3;
				}
				cpsr_write_c(o);
			}
			node = R32(node + SLOT_NEXT);
		}
		if (ch != 0) {
			o = cpsr_read();
			cpsr_write_c(o | 0xC0);
			if (R8(blk + TXQ_REAP) == 0) {
				R8(blk + TXQ_REAP) = 1;
				x = R32(TX_REAP_LIST);
				R32(blk + TXQ_REAP_NEXT) = x;
				R32(TX_REAP_LIST) = blk;
			}
			cpsr_write_c(o);
		} else if (R8(blk + TXQ_REAP) == 0 && R32(blk + TXQ_LEVEL_NEXT) == 1) {
			os_mu_unit_reset((uint8_t *)(uintptr_t)blk);
		}
	}
done:
	if (f == 0)
		R32(p + STN_RATE) = q;
	else
		R32(p + STN_MU_RATE) = q;
	return f;
}

/* ------------------------------------------------------------------ 0x337B8 */
/* stock 0x337B8 (6 arguments p, a, f, c, d, e): when the word +0x1C of the block p is
 * set, as os_queues_limit for the one block p whose owner is the word +0x2C = s (limit from the word +0x54 of s,
 * os_scale used when f == 1 or the word has bit 1), then, when the byte +0x3B differs from f and the records s +0xF8 ->
 * +0x30 are present, the chain of the second record is detached (byte +0x35 = 1 on the first, +0x70 / +0x28 links, the
 * halfword QUEUES_READY or-ed with the halfword +0x10 of the head when it was empty).  In every case, with the IRQs
 * masked, the bytes +0x3A = a, +0x3B = f, the word +0x3C = c, the byte +0x40 = d and the halfword +0x42 = e are stored.
 * Returns the CPSR read before the stores.
 * Step agg1 (OS_TX_AGG_LIMIT), not in the stock: c, the bytes of an A-MPDU that the client takes, is cut to OS_AGG_BYTES.  A VHT client takes 1 MB: with A-MSDUs the 5.4 ms of
 * a full unit hold up to 448 frames.  A host that leaves fewer frames here (256 with our driver, to keep the delays short) never fills one: the stock waits 1 ms for more, sends all it
 * has in one unit, and then has nothing ready behind it.  Two units of 0x28000 bytes fit in these 256 frames.  HT clients, slow ones and those without A-MSDU stay below it.
 * Step vary1 raises OS_AGG_BYTES to 0x5C000, two units of which do not: each unit is then cut to half of what the host leaves here, unit_bytes() of os/rules.h. */
#define OS_AGG_BYTES 0x5C000
uint32_t os_queue_limit(uint32_t p, uint32_t a, uint32_t f, uint32_t c, uint32_t d, uint32_t e)
{
	uint32_t s, w, x, hdr, v, lim, cnt, ch, node, o, grp, n, h, t;

	if (R32(p + TXQ_FRAMES) == 0)
		goto tail;
	s = R32(p + TXQ_STA);
	hdr = 0x1C;
	w = R32(s + STN_RATE);
	if (R8(s + STN_QOS) != 0)
		hdr = 0x1E;
	if (R8(s + STN_TX_DS) == 3)
		hdr += 6;
	x = R32(w + RTE_WORD);
	if ((x & 3) == 0)
		v = 0xFFF;
	else if (f == 1 || (x & 2) != 0)
		v = os_scale((const uint32_t *)(uintptr_t)w, 0x156C, 0) - 7;
	else
		v = 0xFFF;
	lim = v - hdr;
	x = R8(p + TXQ_AIR_HEAD);
	cnt = (R8(p + TXQ_SLOT_COUNT) + R8(p + TXQ_SLOT_HEAD) - x) & 0xFF;
	node = TXQ_SLOT(p, x);
	ch = 0;
	for (n = 0; n < cnt; n++) {
		if (R16(node + SLOT_BYTES) > lim) {
			o = cpsr_read();
			cpsr_write_c(o | 0xC0);
			if (R8(node + SLOT_STATE) != 3) {
				x = R32(p + TXQ_LOST);
				R32(p + TXQ_LOST) = x + R8(node + SLOT_FRAMES);
				ch++;
				R8(node + SLOT_STATE) = 3;
			}
			cpsr_write_c(o);
		}
		node = R32(node + SLOT_NEXT);
	}
	if (ch != 0) {
		o = cpsr_read();
		cpsr_write_c(o | 0xC0);
		if (R8(p + TXQ_REAP) == 0) {
			R8(p + TXQ_REAP) = 1;
			x = R32(TX_REAP_LIST);
			R32(p + TXQ_REAP_NEXT) = x;
			R32(TX_REAP_LIST) = p;
		}
		cpsr_write_c(o);
	} else if (R8(p + TXQ_REAP) == 0 && R32(p + TXQ_LEVEL_NEXT) == 1) {
		os_mu_unit_reset((uint8_t *)(uintptr_t)p);
	}
	if (R8(p + TXQ_AMPDU_MAX) == f)
		goto tail;
	grp = R32(s + STN_GROUP);
	if (grp == 0)
		goto tail;
	h = R32(grp + MUG_CURRENT);
	if (h == 0)
		goto tail;
	R8(grp + MUG_CHANGED) = 1;
	if (R8(h + TXQ_REAP) != 0)
		goto tail;
	if (R32(grp + MUG_FIRST) == h) {
		x = R32(h + TXQ_READY_NEXT);
		R32(grp + MUG_FIRST) = x;
	} else if (R32(h + TXQ_READY_NEXT) != 1) {
		goto tail;
	}
	t = R32(h + TXQ_READY_LIST);
	x = R32(t + RLIST_FIRST);
	R32(h + TXQ_READY_NEXT) = x;
	if (R32(t + RLIST_FIRST) == 0) {
		R32(t + RLIST_LAST) = h;
		w = R16(t + RLIST_BIT);
		x = R16(QUEUES_READY);
		R16(QUEUES_READY) = (uint16_t)(x | w);
	}
	R32(t + RLIST_FIRST) = h;
tail:
	if (c > OS_AGG_BYTES)
		c = OS_AGG_BYTES;
	o = cpsr_read();
	cpsr_write_c(o | 0xC0);
	R8(p + TXQ_DENSITY) = (uint8_t)a;
	R8(p + TXQ_AMPDU_MAX) = (uint8_t)f;
	R32(p + TXQ_AMPDU_BYTES) = c;
	R8(p + TXQ_AMSDU_MAX) = (uint8_t)d;
	R16(p + TXQ_MPDU_BYTES) = (uint16_t)e;
	cpsr_write_c(o);
	return o;
}
