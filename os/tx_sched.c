/* tx_sched.c - transmit scheduler: queues and channels */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- a frame is taken by its queue when the limits of the queue, of its station, of its interface and of the whole allow it */

uint32_t os_rand(void);
uint32_t os_mu_unit_reset(uint8_t *p);

/* An entry L of TX_LIMITS against what is held, cnt frames and len words: 2 when both are below the low limits; else 1 when both are
 * below the high ones; else 0. */
static inline int lim_check(uint32_t L, uint32_t cnt, uint32_t len)
{
	int room = 0;

	if (cnt < R32(L + TXL_FRAMES_HIGH) && len < R32(L + TXL_WORDS_HIGH))
		room = 1;
	if (cnt < R32(L + TXL_FRAMES_LOW) && len < R32(L + TXL_WORDS_LOW))
		room = 2;
	return room;
}

/* stock 0x2493C (a = the frame, HTX; q = the queue; c = the clock; d = flags added to those of the frame; e, on the stack = the cell of a frame sent to
 * several queues, else 0): the frame goes in a cell at the end of the queue.
 * - It is refused when it is a TCP acknowledgment made useless (os_frames_post_batch), when it has less than 2 bytes, for a queue being emptied (TXQ_REAP 2
 *   and above) or without limits.
 * - A frame with its 802.11 header escapes the limits. For the others, what is held by the queue, by its station, by its interface and in all is compared in
 *   this order with the limits of each: above the high ones the frame is refused; below the low ones the search ends; between them the chance of this level
 *   (.._DROP_LEVEL, out of 256) counts and the next level is looked at. The highest of the chances met decides.
 * - Refused: TXQ_LOST counts it, its cell is finished at once unless it is a copy (e); the result is 1. Without a free cell: COUNT_NO_CELL, the result is -1.
 *   Taken: the result is 0; the addresses are those of the frame where the station or the interface do not give them (STN_TX_DS), and TXQ_LEVEL is worked out
 *   again (os_mu_unit_reset) when the queue reaches TXQ_FULL_FRAMES or TXQ_FULL_WORDS. */
int32_t os_frame_queue(uint32_t a, uint32_t q, uint32_t c, uint32_t d, uint32_t e)
{
	uint32_t u = R32(q + TXQ_STA), v = R32(q + TXQ_BSS), cell = R32(TX_CELL_FREE), w, n, f, lv, L, k, t, x;
	int ok;

	if (cell == 0) {
		R32(COUNT_NO_CELL)++;
		return -1;
	}
	w = R32(a + HTX_CONTROL);
	n = w & 0x3FFF;
	f = d | (w >> 26);
	if ((w >> 26) & 4) {
		if (R32(a + HTX_TCP_PORTS) == 0xFFFFFFFF && R32(a + HTX_TCP_SEQ) == 0xFFFFFFFF)
			goto refuse;
	}
	if ((n < 2 && !(f & 1)) || R8(q + TXQ_REAP) >= 2)
		goto refuse;
	L = R32(q + TXQ_LIMITS);
	if (L == 0)
		goto refuse;
	if (!(f & 1)) {
		ok = lim_check(L, R32(q + TXQ_FRAMES), R32(q + TXQ_WORDS));
		if (ok == 0) {
			R32(COUNT_QUEUE_FULL)++;
			goto refuse;
		}
		if (ok == 1) {
			lv = R8(q + TXQ_DROP_LEVEL);
			L = R32(u + STN_LIMITS);
			if (L == 0)
				goto refuse;
			ok = lim_check(L, R32(u + STN_FRAMES), R32(u + STN_WORDS));
			if (ok == 0)
				goto refuse;
			if (ok == 1) {
				x = R8(u + STN_DROP_LEVEL);
				if (lv < x)
					lv = x;
				L = R32(v + BSS_LIMITS);
				if (L == 0)
					goto refuse;
				ok = lim_check(L, R32(v + BSS_FRAMES), R32(v + BSS_WORDS));
				if (ok == 0)
					goto refuse;
				if (ok == 1) {
					x = R8(v + BSS_DROP_LEVEL);
					if (lv < x)
						lv = x;
					L = R32(TX_TOTAL_LIMITS);
					if (L == 0)
						goto refuse;
					ok = lim_check(L, R32(TX_HELD_FRAMES), R32(TX_HELD_WORDS));
					if (ok == 0)
						goto refuse;
					if (ok == 1) {
						x = R8(TX_TOTAL_DROP);
						if (lv < x)
							lv = x;
					}
				}
			}
			if (lv != 0) {
				if ((os_rand() & 0xFF) < lv)
					goto refuse;
			}
		}
	}
	R32(TX_CELL_FREE) = R32(cell + CELL_NEXT);
	R32(TX_CELL_COUNT)--;
	R32(cell + CELL_NEXT) = 0;
	R32(cell + CELL_DATA) = R32(a + HTX_DATA);
	R16(cell + CELL_BYTES) = n;
	R8(cell + CELL_FLAGS) = f;
	R32(cell + CELL_TIME) = c;
	if (f & 1) {
		R32(cell + CELL_ADDRS) = R32(a + HTX_ADDRS);
		R32(cell + CELL_ADDRS + 4) = R32(a + HTX_ADDRS + 4);
		R32(cell + CELL_ADDRS + 8) = R32(a + HTX_ADDRS + 8);
	} else {
		k = (R8(u + STN_TX_DS) & 1) || (R8(u + STN_ADDR) & 1) ? a : u;
		R16(cell + CELL_DST) = R16(k);
		R16(cell + CELL_DST_1) = R16(k + 2);
		R16(cell + CELL_DST_2) = R16(k + 4);
		k = (R8(u + STN_TX_DS) & 2) ? a + HTX_SRC : v;
		R16(cell + CELL_SRC) = R16(k);
		R16(cell + CELL_SRC_1) = R16(k + 2);
		R16(cell + CELL_SRC_2) = R16(k + 4);
	}
	if (e != 0) {
		R32(cell + CELL_USER) = e;
		R8(cell + CELL_COPIES) = 1;
		R8(e + CELL_COPIES) = R8(e + CELL_COPIES) + 1;
		R32(TX_SHARED)++;
	} else {
		R32(cell + CELL_USER) = R32(a + HTX_USER);
		R8(cell + CELL_COPIES) = 0;
	}
	R32(q + TXQ_FRAMES)++;
	t = (n + 0x11) >> 2;
	R32(q + TXQ_WORDS) += t;
	R32(u + STN_FRAMES)++;
	R32(u + STN_WORDS) += t;
	R32(v + BSS_FRAMES)++;
	R32(v + BSS_WORDS) += t;
	R32(TX_HELD_FRAMES)++;
	R32(TX_HELD_WORDS) += t;
	if (R32(q + TXQ_FIRST) != 0) {
		R32(R32(q + TXQ_LAST) + CELL_NEXT) = cell;
		R8(q + TXQ_CELL_FLAGS) = R8(q + TXQ_CELL_FLAGS) | f;
	} else {
		R32(q + TXQ_FIRST) = cell;
		R8(q + TXQ_CELL_FLAGS) = f;
	}
	x = R32(q + TXQ_UNPACKED);
	R32(q + TXQ_LAST) = cell;
	if (x == 0)
		R32(q + TXQ_UNPACKED) = cell;
	if (R32(q + TXQ_FRAMES) >= R32(q + TXQ_FULL_FRAMES) || R32(q + TXQ_WORDS) >= R32(q + TXQ_FULL_WORDS))
		os_mu_unit_reset((uint8_t *)(uintptr_t)q);
	return 0;

refuse:
	R32(q + TXQ_LOST)++;
	if (e == 0) {
		R32(TX_CELL_FREE) = R32(cell + CELL_NEXT);
		R32(TX_CELL_COUNT)--;
		R32(cell + CELL_NEXT) = R32(TX_CELL_DONE);
		R32(TX_CELL_DONE) = cell;
		R32(cell + CELL_USER) = R32(a + HTX_USER);
		R8(cell + CELL_COPIES) = 0;
		R8(cell + CELL_FLAGS) = f;
	}
	return 1;
}

/* ---- a request of the host queued, and two interrupts */

/* stock 0x3DDFC: the request f of the host has been copied: the host gets its place back (REG_OFFCHAN_TAIL, an interrupt), and it goes at the end of the
 * queue of its priority. Returns the
 * rings. */
uint32_t os_visit_queued(uint32_t f)
{
	const uint32_t slot = OFFCHAN_SLOT;
	uint32_t e, rings;

	R32(REG_OFFCHAN_TAIL) = R32(R32(slot) + VRG_READ);
	R32(REG_HOST_IRQ) = 0x8000;
	e = OFFCHAN_QUEUE_0 + VQU_SIZE * R8(f + VIS_QUEUE);
	if (R32(e + VQU_COUNT)) {
		R32(R32(e + VQU_LAST) + VIS_NEXT) = f;
		R32(f + VIS_PREVIOUS) = R32(e + VQU_LAST);
		R32(e + VQU_LAST) = f;
		R32(f + VIS_NEXT) = 0;
	} else {
		R32(e + VQU_FIRST) = f;
		R32(e + VQU_LAST) = f;
		R32(f + VIS_NEXT) = 0;
		R32(R32(e + VQU_FIRST) + VIS_PREVIOUS) = 0;
	}
	R32(e + VQU_COUNT) = R32(e + VQU_COUNT) + 1;
	R32(OFFCHAN_WAITING) = R32(OFFCHAN_WAITING) + 1;
	rings = R32(slot);
	R32(rings + VRG_READ_DONE) = R32(rings + VRG_READ);
	return rings;
}

/* stock 0x126C (pushes r4, lr): under masked IRQ, bit 2 of TASK_PENDING raised; when the word was 0, the ThreadX object
 * CMD_SEMAPHORE is given back (ROM ROM_SEMAPHORE_PUT, the result).  Returns the old word when it was not 0. */
uint32_t os_flag_raise(void)
{
	uint32_t s = cpsr_read(), o, r;

	cpsr_write_c(s | 0x80);
	o = R32(TASK_PENDING);
	R32(TASK_PENDING) = o | 4;
	r = o ? o : TX1(ROM_SEMAPHORE_PUT)(CMD_SEMAPHORE);
	cpsr_write_c(s);
	return r;
}

/* stock 0x2251C (pushes r4, lr): ~8 to REG_TIMER_CAUSE, the ThreadX object DP_SEMAPHORE given back (ROM ROM_SEMAPHORE_PUT, result dropped), the
 * 64-bit word COUNT_DMA_IRQS counted.  Returns its address. */
uint32_t os_dma_irq(void)
{
	const uint32_t c = COUNT_DMA_IRQS;
	uint32_t lo, hi;

	R32(REG_TIMER_CAUSE) = ~8u;
	TX1(ROM_SEMAPHORE_PUT)(DP_SEMAPHORE);
	lo = R32(c);
	hi = R32(c + 4);
	hi += (lo == 0xFFFFFFFF);
	R32(c) = lo + 1;
	R32(c + 4) = hi;
	return c;
}

/* ---- of the newdp_dma_process task 0x220B8, 0x3DFA4 (the transmit scheduler: the timer window, the pending node, and the take of the next node of
 * the six queues, with the rate word of its first frame posted to DP + 0x210) */

uint32_t os_list_push_first(uint32_t l, uint32_t n);


/* the rate index of the type byte t of a node (stock: the compare tree 0x3E150-0x3E36C) */
static uint32_t rate_idx(uint32_t t)
{
	if (t == 0)
		return 0;
	if (t <= 0xE)
		return t - 1;
	if (t >= 0x24 && t <= 0x30 && !(t & 1))
		return 0xE + (t - 0x24) / 2;
	if (t >= 0x34 && t <= 0x40 && !(t & 3))
		return 0x15 + (t - 0x34) / 4;
	if (t >= 0x64 && t <= 0x90 && !(t & 3))
		return 0x19 + (t - 0x64) / 4;
	if (t >= 0x95 && t <= 0xB5 && ((t - 0x95) & 3) == 0)
		return 0x25 + (t - 0x95) / 4;
	if (t >= 0xB7 && t <= 0xB9)
		return t - 0x89;
	if (t >= 0xBB && t <= 0xBD)
		return t - 0x8A;
	if (t == 0xC0 || t == 0xC4)
		return 0x34 + (t - 0xC0) / 4;
	return 0xE;
}

/* stock 0x3DFA4: the next visit of another channel begins, if one is asked for:
 * - SWITCH_FORBIDDEN follows the beacons: raised 100 us before the guard time (REG_BEACON_GUARD) after the last one is over, dropped 1 ms after
 * - nothing more while a visit is under way; the record of the one that is over goes back to the free ones
 * - one turn out of 1000, the first request is taken from the queues, from OFFCHAN_QUEUE on
 * - for a frame to send (VIS_KIND 1), its rate is chosen here: the slowest one of the band, 1 Mbit/s (long preamble) or 6; OFFCHAN_TX_CONTROL also has the
 *   power and the antennas of
 * OFFCHAN_POWERS */
void os_visit_next(void)
{
	uint32_t now, base, d, w, q, req, s, t, i, x, c, next;

	if (R32(SWITCH_BEACON_SEEN) != 0) {
		now = R32(CLOCK_US);
		d = R32(SWITCH_BEACON_US);
		w = R32(REG_BEACON_GUARD);
		if (now >= d)
			d = now - d;
		else
			d = R32(REG_BEACON_GUARD);
		if (d >= w + 1000) {
			R32(SWITCH_FORBIDDEN) = 0;
			R32(SWITCH_BEACON_SEEN) = 0;
		} else if (d >= w - 100)
			R32(SWITCH_FORBIDDEN) = 1;
	}
	if (R8(OFFCHAN_BUSY) != 0)
		return;
	if (R32(TX_RESET_ON) != 0)
		return;
	if (R32(OFFCHAN_ENDED) != 0) {
		req = R32(OFFCHAN_REQUEST);
		if (req != 0) {
			os_list_push_first(OFFCHAN_FREE, req);
			R32(OFFCHAN_REQUEST) = 0;
		}
		R32(OFFCHAN_ENDED) = 0;
	}
	c = R32(SWITCH_COUNTDOWN);
	R32(SWITCH_COUNTDOWN) = c - 1;
	if ((int32_t)c >= 1)
		return;
	q = R8(OFFCHAN_QUEUE);
	for (; q < 6; q++) {
		base = OFFCHAN_QUEUES + VQU_SIZE * q;
		c = R32(base + 4 + VQU_COUNT);
		if (c == 0) {
			req = 0;
			continue;
		}
		req = R32(base + 4 + VQU_FIRST);
		if (c == 1) {
			R32(base + 4 + VQU_FIRST) = 0;
			R32(base + 4 + VQU_LAST) = 0;
		} else {
			next = R32(req + VIS_NEXT);
			R32(base + 4 + VQU_FIRST) = next;
			R32(next + VIS_PREVIOUS) = 0;
		}
		R32(base + 4 + VQU_COUNT) = R32(base + 4 + VQU_COUNT) - 1;
		R32(OFFCHAN_WAITING) = R32(OFFCHAN_WAITING) - 1;
		if (req == 0)
			continue;
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		R32(OFFCHAN_REQUEST) = req;
		R8(OFFCHAN_QUEUES_HELD) = 0;
		if (R8(req + VIS_KIND) == 1) {
			R16(req + VIS_FRAME + HTX_RATE_CODE) = (R32(req + VIS_CHANNEL) <= 14 ? 8 : 0) << 4;
			x = R32(req + VIS_FRAME + HTX_CONTROL);
			R32(req + VIS_FRAME + HTX_CONTROL) = (x & ~0x3FFC000u) | 0x27A8000;	/* the queue 0x9EA */
			R32(OFFCHAN_TX_CONTROL) = 0;
			t = R32(req + VIS_CHANNEL);
			i = rate_idx(t & 0xFF);
			x = (t <= 14 ? 0 : 5) << 8;
			R32(OFFCHAN_TX_CONTROL) = x;
			x |= (uint32_t)R8(OFFCHAN_POWERS + 3 * i) << 16;
			R32(OFFCHAN_TX_CONTROL) = x;
			x |= (uint32_t)R8(OFFCHAN_POWERS + 3 * i + 1) << 24;
			R32(OFFCHAN_TX_CONTROL) = x;
			R16(req + VIS_FRAME + HTX_RATE_CODE) = R16(req + VIS_FRAME + HTX_RATE_CODE) | 0x2000;
		}
		R8(req + VIS_STEP) = 4;
		R8(OFFCHAN_END_SAID) = 0;
		R8(OFFCHAN_BUSY) = 1;
		cpsr_write_c(s);
		break;
	}
	q = (q + 1) & 0xFF;
	R8(OFFCHAN_QUEUE) = q;
	if (q > 5)
		R8(OFFCHAN_QUEUE) = 0;
	R32(SWITCH_COUNTDOWN) = 1000;
}

/* ---- functions that call the ThreadX kernel of the boot ROM, rewritten in C */

#define TX1(addr) ROM_TX(addr, uint32_t (*)(uint32_t))

/* ------------------------------------------------------------------ 0x3B94C */
/* stock 0x3B94C: BCN_LOAD_TIMER stops, the two loads are 0. Returns 0, or the result of the ROM. */
uint32_t os_load_timer_stop(void)
{
	uint32_t r = 0;

	R8(BCN_LOAD) = 0;
	R8(BCN_LOAD_2) = 0;
	if (R32(BCN_LOAD_READY) != 0 && R32(BCN_LOAD_RUNS) != 0) {
		r = TX1(ROM_TIMER_DEACTIVATE)(BCN_LOAD_TIMER);
		R32(BCN_LOAD_RUNS) = 0;
	}
	return r;
}
