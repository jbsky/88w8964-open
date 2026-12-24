/* dp_rx.c - data path, receive side: rings, copies, batches */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "host_txs.h"

/* ---- the frames decrypted, the words given back to the host for the frames sent, the check of the cipher unit */

/* stock 0x2D090: the frames that the cipher unit has finished decrypting since the last pass (REG_ECU_RX_DONE, and those whose end os_ecu_check found) leave
 * its ring of 100 in order and join RO_PENDING, for the reorder engine (os_ro_rx). The first 64 bytes of each are dropped from the cache.
 * A protected frame with another status than 0x80000200 + its index (bits 13..28 aside) failed: the host gets it as it is, without its key, with the reason
 * CASE_BAD_MIC and 0xA0 bytes at most. A pass that finds none is counted; ECU_RX_ACTIVE_TIME is its clock when the ring is empty. */
void os_ecu_rx_done(void)
{
	uint32_t d = R32(ECU_RX_FOUND) - R32(ECU_RX_FOUND_DONE);
	uint32_t hw, acc, keep, n, s;

	if (d != 0)
		R32(COUNT_ECU_RX_LATE) += 1;
	hw = R32(REG_ECU_RX_DONE);
	acc = R32(STAT_DECRYPT_DONE) + (hw & 0xFFFF);
	hw &= 0xFFFF;
	R32(STAT_DECRYPT_DONE) = acc;
	keep = R32(TASK_CLOCK);
	if (hw == 0 && d == 0) {
		if (R16(ECU_RX_WRITE) == R16(ECU_RX_READ))
			R32(ECU_RX_ACTIVE_TIME) = keep;
		R32(STAT_DECRYPT_NONE) += 1;
		return;
	}
	R32(ECU_RX_ACTIVE_TIME) = keep;
	R32(REG_ECU_RX_ACK) = hw + 0x80000000;
	R32(STAT_DECRYPT_DONE) = acc + d;
	n = hw + d - 1;
	R32(ECU_RX_FOUND_DONE) += d;
	s = R16(ECU_RX_READ);
	if ((int32_t)n >= 0) {
		do {
			uint32_t q = R32(R32(ECU_RX_FRAMES) + (s << 2));
			uint32_t t = R32(ECU_RX_STATUS) + (s << 2);
			uint32_t tag = R32(t);
			uint32_t hdr, a;

			R32(t) = 0;
			hdr = R32(q + ROF_CLEAR);
			for (a = hdr & ~0x1FU; a < hdr + 0x40; a += 0x20)
				dc_inval(a);
			if ((tag & ~0x1FFFE000U) != s + 0x80000200 && (R16(hdr + HDR_CONTROL) & FC_PROTECTED)) {
				uint8_t form = R8(q + ROF_FORM);

				R32(q + ROF_KEY) = 0;
				R32(q + ROF_CTRL) = (R32(q + ROF_CTRL) & ~0x1FU) | CASE_BAD_MIC;
				if (form == FORM_DELETED)
					R32(STAT_DELETED_BAD_MIC) += 1;
				else if (form != FORM_NOTHING)
					R8(q + ROF_FORM) = FORM_FRAME;
				R8(q + ROF_SPECIAL) = 0;
				R16(q + ROF_BYTES_MAX) = 0xA0;
			}
			s++;
			R32(q + ROF_NEXT) = 0;
			if (s == 100)
				s = 0;
			if (R32(RO_PENDING) != 0)
				R32(R32(RO_PENDING_LAST) + ROF_NEXT) = q;
			else
				R32(RO_PENDING) = q;
			R32(RO_PENDING_LAST) = q;
		} while ((int32_t)(n = n - 1) >= 0);
	}
	R16(ECU_RX_READ) = s;
}

/* stock 0x255CC: the words of the frames that are finished (TX_CELL_DONE) go back to the host. The current block takes them, at most 0x40, no further than
 * the end of the ring nor than what the host has read; it is copied (os_host_txdone_sent at the end) when it is full: 0x40, or all that is left before the
 * end of the ring; with OS_TX_STATUS also when its first word has waited TXDONE_AGE.
 * The cell of a copy (a frame sent to several stations, CELL_COPIES) is free at once, and the one of the frame follows with its last copy. The cell of a
 * frame of the firmware (CELL_FLAGS bit 7) gives nothing to the host: its function CELL_CALL, when it is one of the four known, is called with CELL_USER and
 * the address of CELL_SENT, 0 without acknowledgment. */
void os_host_txdone_push(void)
{
	uint32_t hwi = R32(REG_TXDONE_TAIL);
	uint32_t b = R32(HOST_TXDONE_BLOCK);
	uint32_t ri = R32(HOST_TXDONE_WRITE);
	uint8_t c = R8(HOST_TXDONE_WAIT);

	if (c != 0)
		R8(HOST_TXDONE_WAIT) = c - 1;
	while ((int32_t)R32(b + HBLK_COUNT) >= 0) {
		int32_t lim, min = 0x40, cnt;
		uint32_t a, d;

		lim = (int32_t)(hwi - ri);
		if (lim > 0) {
			lim -= 1;
		} else {
			lim = (int32_t)(R32(HOST_TXDONE_SIZE) - ri);
			if (lim < 0x40)
				min = lim;
			if (hwi == 0)
				lim -= 1;
		}
		cnt = (int32_t)R32(b + HBLK_COUNT);
		if (lim > 0x40)
			lim = 0x40;
		while (cnt < lim) {
			uint32_t nd = R32(TX_CELL_DONE);

			if (nd == 0)
				break;
			R32(TX_CELL_DONE) = R32(nd + CELL_NEXT);
			if (R8(nd + CELL_COPIES) != 0) {
				uint8_t k;

				R32(nd + CELL_NEXT) = R32(TX_CELL_FREE);
				R32(TX_CELL_FREE) = nd;
				R32(TX_CELL_COUNT) += 1;
				R32(TX_SHARED) -= 1;
				nd = R32(nd + CELL_USER);
				k = R8(nd + CELL_COPIES) - 1;
				R8(nd + CELL_COPIES) = k;
				if (k != 0)
					goto next;
			}
			if (R8(nd + CELL_FLAGS) & 0x80) {
				uint32_t f = R32(nd + CELL_CALL);

				if (f == AT_VISIT_FRAME_DONE || f == AT_TXCONT_DONE || f == AT_NDP_DONE || f == AT_NDPA_SENT) {
					uint32_t a1 = R32(nd + CELL_DATA) ? 0 : nd + CELL_SENT;

					((void (*)(uint32_t, uint32_t))(uintptr_t)f)(R32(nd + CELL_USER), a1);
				}
			} else {
				uint32_t k = R32(b + HBLK_COUNT);
				uint32_t v = R32(nd + CELL_USER);

				R32(b + HBLK_COUNT) = k + 1;
				R32(b + HBLK_SIZE + (k << 2)) = v;
				R8(HOST_TXDONE_WAIT) = 0;
				if (k == 0)
					R32(b + HBLK_TIME) = R32(TASK_CLOCK);
			}
			R32(nd + CELL_NEXT) = R32(TX_CELL_FREE);
			R32(TX_CELL_FREE) = nd;
			R32(TX_CELL_COUNT) += 1;
next:
			cnt = (int32_t)R32(b + HBLK_COUNT);
		}
		if (cnt > 0 && R32(TASK_CLOCK) - R32(b + HBLK_TIME) >= TXDONE_AGE)
			min = 1;
		if (cnt < min)
			return;
		for (a = (b + HBLK_SIZE) & ~0x1FU; a < b + HBLK_SIZE + ((uint32_t)cnt << 2); a += 0x20)
			dc_clean(a);
		d = R32(R32(PUSH_LAST) + COPY_NEXT);
		R32(d + COPY_CONTROL) = (((uint32_t)cnt << 2) & 0xFFFF) | 0x20000;
		R32(d + COPY_FROM) = b + HBLK_SIZE;
		R32(d + COPY_USER) = b;
		R32(d + COPY_TO) = R32(HOST_TXDONE_RING) + (ri << 2);
		R32(d + COPY_CALL) = AT_HOST_TXDONE_SENT;
		dc_clean(d);
		__asm__ volatile("dsb sy" : : : "memory");
		__asm__ volatile("dmb sy" : : : "memory");
		R32(REG_PUSH_LAST) = d;
		ri += (uint32_t)cnt;
		R32(PUSH_LAST) = d;
		R32(PUSH_ROOM) -= 1;
		if (R32(HOST_TXDONE_SIZE) == ri)
			ri = 0;
		R32(b + HBLK_COUNT) = -(uint32_t)cnt;
		R32(b + HBLK_INDEX) = ri;
		b = R32(b + HBLK_NEXT);
		R32(HOST_TXDONE_BLOCK) = b;
		R32(HOST_TXDONE_WRITE) = ri;
	}
}

/* stock 0xD480811C (p = ECU_PAUSED): the check of the cipher unit, in two calls. The first one asks its two rings to pause (bit 30) and waits until they
 * have; when they have not within the time SLOTS_STATE + 0x1C, one to three frames are finished that the unit does not count, and the words DMA_REGS + 0x68 and +
 * 0x6C say which way they went. The second call resets the unit (bit 31 of DMA_REGS) and ends the pause.
 * Returns those to decrypt << 16 | those to encrypt. */
uint32_t os_ecu_check(uint8_t *p)
{
	uint32_t lo = 0, hi = 0;
	uint8_t s = *p;

	if (s == 0) {
		uint64_t end;

		*p = 1;
		R32(REG_ECU_TX_CTRL) |= 0x40000000;
		R32(REG_ECU_RX_CTRL) |= 0x40000000;
		do {
			if ((R32(REG_ECU_TX_STATE) & 0x40000000) && (R32(REG_ECU_RX_STATE) & 0x40000000))
				break;
		} while (R32(REG_ECU_STATE) != 2);
		end = (uint64_t)R32(REG_CLOCK_HIGH) << 32;
		end |= R32(CLOCK_US);
		end += R32(ECU_WAIT_US);
		for (;;) {
			uint64_t now;
			uint32_t st, kd;

			if ((R32(REG_ECU_TX_STATE) & 0x40000000) && (R32(REG_ECU_RX_STATE) & 0x40000000))
				break;
			now = (uint64_t)R32(REG_CLOCK_HIGH) << 32;
			now |= R32(CLOCK_US);
			if (end >= now)
				continue;
			st = R32(DMA_REGS + 0x68);
			kd = R32(DMA_REGS + 0x6C);
			if ((kd & 0xFFFF) == 7) {
				if (st & 0x200)
					hi++;
				else
					lo++;
			} else if ((kd & 0xFFFF) == 3) {
				if (st & 0x200)
					hi++;
				else
					lo++;
				if ((kd & 0xFFFF0000) == (st & 0xFFFF0000)) {
					if (st & 0x2000000)
						hi = (hi + 1) & 0xFFFF;
					else
						lo = (lo + 1) & 0xFFFF;
				} else {
					if (st & 0x2000000)
						hi = (hi + 1) & 0xFFFF;
					else
						lo = (lo + 1) & 0xFFFF;
					if (kd & 0x2000000)
						hi = (hi + 1) & 0xFFFF;
					else
						lo = (lo + 1) & 0xFFFF;
				}
			}
			R32(COUNT_ECU_LATE) += 1;
			break;
		}
	} else if (s == 1) {
		R32(REG_ECU_CTRL) &= ~0x80000000U;
		R32(REG_ECU_CTRL) |= 0x80000000U;
		R32(REG_ECU_TX_CTRL) &= ~0x40000000U;
		R32(REG_ECU_RX_CTRL) &= ~0x40000000U;
		*p = 0;
	}
	return lo | hi << 16;
}

uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

typedef void (*dp_cb)(uint32_t);

/* one of the two rings from the memory of the host: `reg` tells the descriptor the engine is at, `prev` and `slot` are the offsets in DP_STATE of the one it
 * was at in the last pass and of the last one posted. The descriptors taken since then, modulo the 0x1B2 of the ring, are free again. Unless the ring is
 * empty, the number n of the copies finished cannot go beyond the COPY_NUMBER of that descriptor: the two rings advance each at its own pace. */
static int32_t ring_done(uint32_t reg, uint32_t prev, uint32_t slot, int32_t n)
{
	uint32_t q = R32(reg);
	int32_t d = (int32_t)(q - R32(DP_STATE + prev));
	int32_t m;

	R32(DP_STATE + prev) = q;
	d >>= 5;
	if (d < 0)
		d += 0x1B2;
	R32(POST_FREE) = d + R32(POST_FREE);
	if (R32(DP_STATE + slot) != q) {
		m = (int32_t)(R32(q + COPY_NUMBER) - R32(POST_DONE));
		if (n > m)
			n = m;
	}
	return n;
}

/* stock 0x238E4: the copies from the memory of the host that the engine has finished, in the order they were posted, whatever their ring: each one leaves the
 * list POST_FIRST and its function is called. POST_ACTIVE_TIME is the clock of the pass when there was one, or when none is under way. */
void os_dp_done(void)
{
	int32_t n = (int32_t)(R32(POST_COUNT) - R32(POST_DONE));
	uint32_t p;

	if (n <= 0) {
		R32(POST_ACTIVE_TIME) = R32(TASK_CLOCK);
		return;
	}
	n = ring_done(REG_POST_TAKEN_0, POST_RING_TAKEN_0 - DP_STATE, POST_RING_LAST_0 - DP_STATE, n);
	n = ring_done(REG_POST_TAKEN_1, POST_RING_TAKEN_1 - DP_STATE, POST_RING_LAST_1 - DP_STATE, n);
	if (n <= 0)
		return;
	p = R32(POST_FIRST);
	R32(POST_ACTIVE_TIME) = R32(TASK_CLOCK);
	R32(POST_DONE) = R32(POST_DONE) + n;
	while (n-- > 0) {
		dp_cb f = (dp_cb)R32(p + COPY_CALL);

		if (f)
			f(R32(p + COPY_USER));
		p = R32(p + COPY_LATER);
	}
	R32(POST_FIRST) = p;
}

/* stock 0x2D3D8: the host is told of the frames handed up (RO_OUT_FIRST): the words RXD_USER, RXD_TIME and RXD_CTRL of their descriptor (struct rx_ring_done
 * in the driver) go in the current block and the descriptor is free again. The block takes at most 0x40 of them, no further than the end of the ring, of
 * which one entry stays empty. It is copied (os_host_rxdone_sent at the end) when it is full, and before that when HOST_RXDONE_WAIT, 2 passes from its last
 * frame, is over or when no frame waits for the reorder engine. */
void os_host_rxdone_push(void)
{
	uint32_t hw = R32(REG_RXDONE_TAIL);
	uint8_t k = R8(HOST_RXDONE_WAIT);
	uint32_t b = R32(HOST_RXDONE_BLOCK);
	uint32_t i = R32(HOST_RXDONE_WRITE);

	if (k)
		R8(HOST_RXDONE_WAIT) = k - 1;
	while ((int32_t)R32(b + HBLK_COUNT) >= 0) {
		int32_t room = (int32_t)(hw - i), w = 0x40, n;
		uint32_t q, x, end;

		if (room > 0) {
			room--;
		} else {
			room = (int32_t)(R32(HOST_RXDONE_SIZE) - i);
			if (room < 0x40)
				w = room;
			if (hw == 0)
				room--;
		}
		if (room > 0x40)
			room = 0x40;
		while ((int32_t)R32(b + HBLK_COUNT) < room) {
			uint32_t e;

			q = R32(RO_OUT_FIRST);
			if (q == 0)
				break;
			R32(RO_OUT_FIRST) = R32(q + RXD_OUT);
			R32(RO_OUT_COUNT) = R32(RO_OUT_COUNT) - 1;
			n = (int32_t)R32(b + HBLK_COUNT);
			R32(b + HBLK_COUNT) = n + 1;
			e = b + 12 * (uint32_t)n;
			{
				uint32_t v0 = R32(q + RXD_USER), v1 = R32(q + RXD_TIME), v2 = R32(q + RXD_CTRL);

				R32(e + HBLK_SIZE) = v0;
				R32(e + HBLK_SIZE + 4) = v1;
				R32(e + HBLK_SIZE + 8) = v2;
			}
			R32(q + RXD_OUT) = R32(RO_DESC_FREE);
			R32(RO_DESC_FREE) = q;
			R8(HOST_RXDONE_WAIT) = 2;
		}
		n = (int32_t)R32(b + HBLK_COUNT);
		if (n < w) {
			if (n == 0)
				return;
			if (R8(HOST_RXDONE_WAIT) != 0 && R32(RO_PENDING) != 0)
				return;
		}
		end = b + 12 * (uint32_t)n + HBLK_SIZE;
		for (x = (b + HBLK_SIZE) & ~0x1Fu; x < end; x += 0x20)
			dc_clean(x);
		os_desc_post(b + HBLK_SIZE, R32(HOST_RXDONE_RING) + 12 * i, (12 * (uint32_t)n) & 0xFFFF, AT_HOST_RXDONE_SENT, b);
		i += n;
		if (R32(HOST_RXDONE_SIZE) == i)
			i = 0;
		R32(b + HBLK_COUNT) = -n;
		R32(b + HBLK_INDEX) = i;
		b = R32(b + HBLK_NEXT);
		R32(HOST_RXDONE_BLOCK) = b;
		R32(HOST_RXDONE_WRITE) = i;
	}
}

/* ---- of the newdp_dma_process task 0x220B8, 0x2F74C (the copy of a received frame into a new block), 0x3FE0C (the search of a 480-byte record by
 * address) */

uint32_t os_acnt_alloc(uint32_t n);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);

/* stock 0x3FE0C (a, n): the first of the n records of 480 bytes at *(DP + 0x218) whose word +6 and half +0xA equal the word a and
 * the half a + 4, else 0.  The stock looks at record 0 alone when n is odd, then two by two while the index is below n (signed):
 * a negative odd n looks at record 0 only. */
uint32_t os_sta_find_first(uint32_t a, int32_t n)
{
	uint32_t t, e;
	int32_t i;

	if (n == 0)
		return 0;
	t = R32(STA_NODES);
	for (i = 0; i < (n & 1); i++)
		if (same_addr(t + STN_BSSID, a))
			return t;
	for (i = n & 1; i < n; i++) {
		e = t + 480 * i;
		if (same_addr(e + STN_BSSID, a))
			return e;
	}
	return 0;
}

/* stock 0x2F74C: the record (ACR) that the host gets of the PPDU c, made of the frame f: all that comes before the body, and this much of the body: the header of the cipher
 * for data, 0x100 bytes at most of the other kinds, nothing when the FCS is wrong.  As in os_rx_task, where the same is done for a frame that is right: a CTS of the PPDU
 * before gets the address of who sent it, and the wrong frame kept in PPDU_BAD is given back, with the bit 1 in ACR_FLAGS. */
void os_rx_copy(uint32_t c, uint32_t f)
{
	uint32_t cts, bad, control, more = 0, acr;

	if (R8(f + RXF_FORMAT) & 0x40) {
		if ((R8(f + RXF_CONTROL) & 7) == 0) {
			cts = R32(R32(c + PPDU_PREV) + PPDU_RECORD);
			if (cts != 0 && R8(cts + ACR_FRAME + RXF_ADDR2) == 0xFF && R8(cts + ACR_FRAME + RXF_CONTROL) == FC_CTS
			    && R32(f + RXF_START) - R32(cts + ACR_FRAME + RXF_START) <= R16(cts + ACR_AIR_TIME) + 0x18u
			    && R16(cts + ACR_FRAME + RXF_ADDR1_2) == R16(f + RXF_ADDR2_2) && R16(cts + ACR_FRAME + RXF_ADDR1_1) == R16(f + RXF_ADDR2_1)
			    && R16(cts + ACR_FRAME + RXF_ADDR1) == R16(f + RXF_ADDR2)) {
				R16(cts + ACR_FRAME + RXF_ADDR2) = R16(f + RXF_ADDR1);
				R16(cts + ACR_FRAME + RXF_ADDR2_1) = R16(f + RXF_ADDR1_1);
				R16(cts + ACR_FRAME + RXF_ADDR2_2) = R16(f + RXF_ADDR1_2);
			}
		}
		control = R16(f + RXF_CONTROL);
		if ((control & 0xC) == 8) {
			if (control & FC_PROTECTED)
				more = (R8(f + RXF_KEY_INDEX) & 0x20) ? 8 : 4;
		} else {
			more = R16(f + RXF_BYTES);
			if (more > 0x100)
				more = 0x100;
		}
	}
	acr = os_acnt_alloc(((more + ACR_SIZE + 3) >> 2) & 0xFF);
	R32(c + PPDU_RECORD) = acr;
	os_memmove_lib((uint8_t *)(acr + ACR_FRAME), (const uint8_t *)f, more + RXF_BODY);
	R16(acr + ACR_AIR_TIME) = R16(c + PPDU_AIR_TIME);
	R16(acr + ACR_RATE) = R16(c + PPDU_RATE);
	R32(acr + ACR_MAP) = 1;
	R32(acr + ACR_MAP + 4) = 0;
	R8(acr + ACR_FLAGS) = 0;
	bad = R32(c + PPDU_BAD);
	if (bad != 0) {
		R8(acr + ACR_FLAGS) = 2;
		R32(c + PPDU_BAD) = 0;
		R16(bad + RXF_BYTES) = R16(bad + RXF_BYTES) | 0x8000;
	}
}

/* ---- the frames to send that came from the host go to their queues */

int32_t os_frame_queue(uint32_t a, uint32_t q, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_tx_quota_step(void);

/* stock 0x24F98 (p = the block, os_host_tx_pull): each of its frames goes to its queue (os_frame_queue), after the host was told that they are read.
 * - A TCP acknowledgment (CELL_FLAGS bit 2) makes the earlier ones of the block useless that have the same ports and a smaller sequence number: their two
 *   words become all ones.
 * - HTX_CONTROL gives the number of the queue; from 0xC00 on it is the one of a group of MC2UC_GROUPS, whose queues each get a copy that shares the cell of
 *   the frame. The group has two levels that leak with the time: CAST_LEVEL grows by 8 for a frame and CAST_LEVEL_BYTES by its bytes, they lose CAST_RATE and
 *   CAST_RATE_BYTES every 1024 us; a frame is refused when one of them is above CAST_BURST such periods, or when the copies would exceed TX_SHARED_MAX. The
 *   cell is finished at once when no queue took the frame. No code of the firmware fills these groups.
 * Then the block is free again. With fewer than TX_CELL_LOW free cells os_tx_quota_step runs and gives the result, else it is TX_CELL_COUNT. */
uint32_t os_frames_post_batch(uint32_t p)
{
	uint32_t n = R32(p + HBLK_COUNT), f0 = p + HBLK_SIZE, end = f0 + (n << 5), fr, w, i, l, s, cell, t, d, m, x, y, a, lo, ip;
	int32_t k, j, nq;

	R32(REG_TX_TAIL) = R32(p + HBLK_INDEX);
	lo = R32(COUNT_TX_FETCHED);
	/* the high word first: lo + n carries into it */
	R32(COUNT_TX_FETCHED + 4) = R32(COUNT_TX_FETCHED + 4) + ((int32_t)n >> 31) + (lo + n < lo);
	R32(COUNT_TX_FETCHED) = lo + n;
	for (a = f0 & ~0x1Fu; a < end; a += 0x20)
		dc_inval(a);
	for (k = (int32_t)(n - 1); k >= 0; k--) {
		ip = f0 + ((uint32_t)k << 5);
		if (!((R32(ip + HTX_CONTROL) >> 26) & 4) || R32(ip + HTX_TCP_PORTS) == 0xFFFFFFFF)
			continue;
		for (j = 0; j < k; j++) {
			x = f0 + ((uint32_t)j << 5);
			if (R32(x + HTX_TCP_PORTS) != R32(ip + HTX_TCP_PORTS) || R32(x + HTX_TCP_SEQ) >= R32(ip + HTX_TCP_SEQ))
				continue;
			R32(x + HTX_TCP_PORTS) = 0xFFFFFFFF;
			R32(x + HTX_TCP_SEQ) = 0xFFFFFFFF;
			for (a = x & ~0x1Fu; a < x + 0x20; a += 0x20)
				dc_clean(a);
		}
	}
	/* k is -1 here, or n - 1 when that is negative: the bound of the stock clean loop, empty unless f0 is unaligned */
	for (a = f0 & ~0x1Fu; a < f0 + ((uint32_t)k << 5); a += 0x20)
		dc_clean(a);
	for (a = f0 & ~0x1Fu; a < end; a += 0x20)
		dc_inval(a);
	t = R32(p + HBLK_TIME);
	for (k = (int32_t)(n - 1), fr = f0; k >= 0; k--, fr += 0x20) {
		w = R32(fr + HTX_CONTROL);
		i = w >> 14 & 0xFFF;
		if (i < 0xC00) {
			os_frame_queue(fr, R32(STA_ROWS) + i * 261 * 32, t, 0, 0);
			continue;
		}
		i = (uint16_t)(i - 0xC00);
		if (i >= 0x200) {
			R32(COUNT_NO_CELL) = R32(COUNT_NO_CELL) + 1;
			continue;
		}
		s = R32(MC2UC_GROUPS) + i * CAST_SIZE;
		l = w & 0x3FFF;
		nq = R8(s + CAST_COUNT);
		R32(s + CAST_FRAMES) = R32(s + CAST_FRAMES) + 1;
		R32(s + CAST_BYTES) = R32(s + CAST_BYTES) + l;
		cell = R32(TX_CELL_FREE);
		if (cell == 0) {
			R32(COUNT_NO_CELL) = R32(COUNT_NO_CELL) + 1;
			continue;
		}
		R32(TX_CELL_FREE) = R32(cell + CELL_NEXT);
		R32(TX_CELL_COUNT) = R32(TX_CELL_COUNT) - 1;
		R32(cell + CELL_USER) = R32(fr + HTX_USER);
		R8(cell + CELL_COPIES) = 0;
		R8(cell + CELL_FLAGS) = 0;
		m = R32(s + CAST_TIME);
		d = t - m;
		if (d >= 0x400) {
			d >>= 10;
			if (R32(s + CAST_BURST) > d) {
				/* the stock stores the words twice, before and after the floor: the order of the writes is kept */
				x = R32(s + CAST_LEVEL) - R32(s + CAST_RATE) * d;
				R32(s + CAST_LEVEL) = x;
				R32(s + CAST_TIME) = m + (d << 10);
				if ((int32_t)x <= 0)
					x = 0;
				R32(s + CAST_LEVEL) = x;
				y = R32(s + CAST_LEVEL_BYTES) - R32(s + CAST_RATE_BYTES) * d;
				R32(s + CAST_LEVEL_BYTES) = y;
				if ((int32_t)y <= 0)
					y = 0;
				R32(s + CAST_LEVEL_BYTES) = y;
			} else {
				R32(s + CAST_LEVEL) = 0;
				R32(s + CAST_TIME) = t;
				R32(s + CAST_LEVEL_BYTES) = 0;
			}
		}
		if (R32(s + CAST_BURST) * R32(s + CAST_RATE) < R32(s + CAST_LEVEL) || R32(s + CAST_BURST) * R32(s + CAST_RATE_BYTES) < R32(s + CAST_LEVEL_BYTES) ||
		    R32(TX_SHARED_MAX) < R32(TX_SHARED) + nq) {
			R32(s + CAST_REFUSED) = R32(s + CAST_REFUSED) + 1;
		} else {
			R32(s + CAST_LEVEL_BYTES) = R32(s + CAST_LEVEL_BYTES) + l;
			R32(s + CAST_LEVEL) = R32(s + CAST_LEVEL) + 8;
			for (j = nq - 1; j >= 0; j--) {
				if (os_frame_queue(fr, R32(s + CAST_QUEUES + 4 * j), t, 0, cell)) {
					R32(s + CAST_LOST) = R32(s + CAST_LOST) + 1;
				} else {
					x = R32(s + CAST_QUEUED);
					R32(s + CAST_QUEUED_BYTES) = R32(s + CAST_QUEUED_BYTES) + l;
					R32(s + CAST_QUEUED) = x + 1;
				}
			}
			if (R8(cell + CELL_COPIES))
				continue;
		}
		R32(cell + CELL_NEXT) = R32(TX_CELL_DONE);
		R32(TX_CELL_DONE) = cell;
	}
	R32(p + HBLK_COUNT) = 0;
	x = R32(TX_CELL_COUNT);
	if (x < R32(TX_CELL_LOW))
		return os_tx_quota_step();
	return x;
}
