/* dp_task.c - the data path task and its queues */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "host_txs.h"

/* ---- the data path task: an endless loop, one pass of all the stages each time it is woken */

void os_dp_done(void);
void os_dp_queue(void);
void os_tx_sched_pass(void);
void os_host_txdone_push(void);
void os_ro_rx(void);
void os_rx_task(void);
void os_dp_tx_done(void);
uint32_t os_ecu_check(uint8_t *p);
void os_ecu_tx_done(void);
void os_ecu_rx_done(void);
void os_host_tx_pull(void);
void os_rate_done(void);
uint32_t os_ro_expire(void);
void os_host_rx_pull(void);
void os_host_rxdone_push(void);
void os_acnt_push(void);
void os_visit_pull(void);
void os_visit_next(void);
uint32_t os_visit_turn(void);
uint32_t os_rate_tick(void);
uint32_t os_mu_report_send(void);
void os_ndpa_gate(uint32_t s);
uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_dp_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

typedef uint32_t (*post_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

#define IRQ_RX_DONE	0x40000u
#define LIM_T   0x2DC6C0u       /* clock stamp limit */


#define SPLIT_OVER(l)   ((l) > 0x800)

/* The copies that other tasks ask for, in the list `head`: each of its nodes is {next, function called at the end, its argument, the entries}, an entry
 * {length, from, to}, and a length of 0 ends them. They are posted as long as `cnt` (how many of them may still be posted) and `lim` (the places of the ring)
 * are above 0: 0x800 bytes at a time, the entry moving on in place; the last copy of a node carries it to `cb` and the node leaves the list.
 * As in the stock, both counts are read again each time, but not the entry once it has moved on; the argument of the other copies is 0. */
static inline __attribute__((always_inline))
/* The copies that wait in the list at head (the word 0 of each is the next one, the word 0xC the first of its parts, HPT) are posted while cnt and lim, the places left, are
 * above 0. A part of more than 0x800 bytes goes in several posts; the last one alone has the record as its argument. */
void post_list(uint32_t head, uint32_t cnt, uint32_t lim, post_t post, uint32_t cb)
{
	uint32_t fp, r4, r0, a, b, c, s;

	fp = R32(head);
	if (fp == 0)
		return;
	for (;;) {
		r4 = R32(fp + 0xC);
		for (;;) {
			r0 = R32(cnt);
			if ((int32_t)r0 <= 0)
				return;
			if ((int32_t)R32(lim) <= 0)
				return;
			R32(cnt) = r0 - 1;
			r0 = R32(r4 + HPT_BYTES);
			if (SPLIT_OVER(r0)) {
				a = R32(r4 + HPT_FROM);
				b = R32(r4 + HPT_TO);
				post(a, b, 0x800, cb, 0);
				a = R32(r4 + HPT_TO);
				b = R32(r4 + HPT_BYTES);
				c = R32(r4 + HPT_FROM);
				R32(r4 + HPT_TO) = a + 0x800;
				R32(r4 + HPT_BYTES) = b - 0x800;
				R32(r4 + HPT_FROM) = c + 0x800;
				continue;
			}
			if (R32(r4 + HPT_SIZE) != 0) {
				a = R32(r4 + HPT_FROM);
				b = R32(r4 + HPT_TO);
				post(a, b, (uint16_t)r0, cb, 0);
				r4 += HPT_SIZE;
				R32(fp + 0xC) = r4;
				continue;
			}
			break;
		}
		r0 = R16(r4 + HPT_BYTES);
		a = R32(r4 + HPT_FROM);
		b = R32(r4 + HPT_TO);
		post(a, b, (uint16_t)r0, cb, fp);
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		fp = R32(fp);
		R32(head) = fp;
		cpsr_write_c(s);
		if (fp == 0)
			return;
	}
}

/* stock 0x220B8 (never returns): each time DP_SEMAPHORE is given, once what was given before is taken off it, one pass, unless the firmware is not started
 * (GATE).
 * - The clock of the pass, TASK_CLOCK; the copies finished; once in ECU_CHECK_PERIOD passes the check of the cipher unit, which os_ecu_check needs two calls
 *   for: the frames whose end was missed are added to ECU_RX_FOUND and ECU_TX_FOUND; the frames that leave the cipher unit.
 * - To send: the entries of the host, the queues to give back (os_dp_queue), the reports for the rates, the scheduler, the words for the host.
 * - Received: the reorder engine, the new frames, the reorder windows that have waited too long, the empty buffers of the host, the frames for it, the
 *   accounting records.
 * - For the other tasks: their copies (PUSH_WAITING, POST_WAITING), then the function they want this one to run (RPC_FUNCTION).
 * - With CHANNEL_MUTEX, the off-channel visits: it is given back unless a visit is under way (OFFCHAN_BUSY), taken when it is free, and kept for the next
 *   pass when the visit has just begun; when another task has it, they wait.
 * - os_rate_tick, os_mu_report_send, and when NDPA is set the sounding announcement of the next station, once in so many passes.
 * - An interrupt 18 for the host, frames received, 3 s after the last one of these.
 * Quirks of the stock: the owner of the mutex that ROM_MUTEX_INFO gives is the one of the last pass when it writes nothing; the result of the second
 * os_ecu_check is dropped. */
void os_dp_task(void)
{
	volatile uint32_t out = 0;
	uint32_t sb, r0, r1, g;

	sb = R32(CLOCK_US);
	for (;;) {
		do
			r0 = TX2(ROM_SEMAPHORE_GET)(DP_SEMAPHORE, 0);
		while (r0 == 0);
		TX2(ROM_SEMAPHORE_GET)(DP_SEMAPHORE, 0xFFFFFFFFu);
		R32(TASK_CLOCK) = R32(CLOCK_US);
		if (R32(STATIONS_READY) == 0)
			continue;
		os_dp_done();
		os_dp_tx_done();
		r0 = R32(ECU_CHECK_COUNT);
		R32(ECU_CHECK_COUNT) = r0 + 1;
		if (r0 > R32(ECU_CHECK_PERIOD)) {
			R32(ECU_CHECK_COUNT) = 0;
			r0 = os_ecu_check((uint8_t *)(uintptr_t)(ECU_PAUSED));
			R32(ECU_RX_FOUND) = R32(ECU_RX_FOUND) + (r0 >> 16);
			r1 = R32(ECU_TX_FOUND);
			R32(ECU_TX_FOUND) = r1 + (uint16_t)r0;
		}
		os_ecu_tx_done();
		os_ecu_rx_done();
		if (R8(ECU_PAUSED) != 0)
			os_ecu_check((uint8_t *)(uintptr_t)(ECU_PAUSED));
		os_host_tx_pull();
		os_dp_queue();
		os_rate_done();
		os_tx_sched_pass();
		os_host_txdone_push();
		os_ro_rx();
		os_rx_task();
		os_ro_expire();
		os_host_rx_pull();
		os_host_rxdone_push();
		os_acnt_push();
		post_list(PUSH_WAITING, PUSH_WAITING_LEFT, PUSH_ROOM, os_desc_post, AT_POST_DONE_TX);
		post_list(POST_WAITING, POST_WAITING_LEFT, POST_FREE, os_dp_post, AT_POST_DONE_RX);
		r1 = R32(RPC_FUNCTION);
		if (r1 != 0) {
			r0 = ((uint32_t (*)(uint32_t))(uintptr_t)r1)(R32(RPC_ARGUMENT));
			R32(RPC_RESULT) = r0;
			R32(RPC_FUNCTION) = 0;
			TX1(ROM_SEMAPHORE_PUT)(RPC_DONE);
		}
		if (R8(OFFCHAN_BUSY) == 0)
			TX1(ROM_MUTEX_PUT)(CHANNEL_MUTEX);
		ROM_TX(ROM_MUTEX_INFO, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))
			(CHANNEL_MUTEX, 0, 0, (uint32_t)(uintptr_t)&out, 0, 0, 0);
		r0 = out;
		if (r0 == 0) {
			if (TX2(ROM_MUTEX_GET)(CHANNEL_MUTEX, 0) == 0) {
				os_visit_pull();
				os_visit_next();
				r0 = os_visit_turn();
				r1 = R8(OFFCHAN_BUSY);
				if (r1 == 0 || r0 == 0)
					TX1(ROM_MUTEX_PUT)(CHANNEL_MUTEX);
			}
		} else if (r0 == DP_THREAD) {
			os_visit_pull();
			os_visit_next();
			os_visit_turn();
			if (R8(OFFCHAN_BUSY) == 0)
				TX1(ROM_MUTEX_PUT)(CHANNEL_MUTEX);
		}
		os_rate_tick();
		os_mu_report_send();
		if (R32(BF_ON) != 0) {
			r0 = R32(NDPA_COUNT);
			R32(NDPA_COUNT) = r0 + 1;
			if (!(r0 < R32(NDPA_PASSES))) {
				if (R32(NDPA_STATION) > 0x12C)
					R32(NDPA_STATION) = 0;
				g = R32(NDPA_STATION);
				os_ndpa_gate(g);
				R32(NDPA_STATION) = R32(NDPA_STATION) + 1;
				R32(NDPA_COUNT) = 0;
			}
		}
		r1 = R32(TASK_CLOCK);
		if (!(LIM_T >= r1 - sb)) {
			R32(REG_HOST_IRQ) = IRQ_RX_DONE;
			sb = R32(TASK_CLOCK);
		}
		R32(TASK_PASSES) = R32(TASK_PASSES) + 1;
	}
}

/* ---- the slots of the queues are given back */

uint32_t os_acnt_alloc(uint32_t n);
uint32_t os_mu_unit_reset(uint8_t *p);

/* the fate of the slot e, noted in the word of the host of each of its frames, the cells c .. last, when the host asked for it; neither a frame of ours nor a
 * copy of a frame sent to several stations has such a word */
static void frames_fate(uint32_t e, uint32_t c, uint32_t last)
{
	const uint32_t fate = ((R8(e + SLOT_FLAGS) & SLOT_ACKED) ? TXDONE_ACKED : 0) | (uint32_t)R8(e + SLOT_TRIES) << TXDONE_TRIES;

	for (;; c = R32(c + CELL_NEXT)) {
		if (!(R8(c + CELL_FLAGS) & 0x80) && R8(c + CELL_COPIES) == 0 && (R32(c + CELL_USER) & TXDONE_WANTED))
			R32(c + CELL_USER) |= fate;
		if (c == last)
			return;
	}
}

/* stock 0x25C60: the queues of TX_REAP_LIST, each one with the work that TXQ_REAP asks.
 * - 1: the finished slots (SLOT_STATE 3) are given back, also those behind a slot sent and not acknowledged (2), up to the first one that was never sent; a
 *   finished one that is still being copied, encrypted or sent (SLOT_POST 3 and above) ends the walk, and the work is asked again.
 * - 2 and above: every slot up to the first one being copied, encrypted or sent. When none is left, all the frames of the queue are finished, packed or not:
 *   TXQ_LOST counts them, an accounting record says how many and why, and a queue with aggregation has to send a block ack request (TXQ_CONTROL bit 7) when
 *   it had slots, except to a group.
 * A slot gives back its cells (TX_CELL_DONE) and its buffer. The ring of the queue moves on behind the first slots given back; what is held by the queue, its
 * station, its interface and in all goes down. When nothing is left to do the level of the queue is worked out again (os_mu_unit_reset). */
void os_dp_queue(void)
{
	uint32_t s, q, nx, k, e, cnt, i, n, bytes, sum, rest, prev, st, c, t, blk;

	s = cpsr_read();
	cpsr_write_c(s | 0xC0);
	nx = R32(TX_REAP_LIST);
	R32(TX_REAP_LIST) = 0;
	cpsr_write_c(s);
	if (nx == 0)
		return;
	do {
		q = nx;
		nx = R32(q + TXQ_REAP_NEXT);
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		k = R8(q + TXQ_REAP);
		R8(q + TXQ_REAP) = 0;
		cpsr_write_c(s);
		bytes = 0;
		sum = 0;
		n = 0;
		e = TXQ_SLOT(q, R8(q + TXQ_SLOT_HEAD));
		cnt = R8(q + TXQ_SLOT_COUNT);
		if (k == 1) {
			rest = 0;
			prev = 0;
			if ((int32_t)(cnt + 1) > 1) {
				for (i = 1; ; ) {
					t = R8(e + SLOT_STATE);
					if (t == 2) {
						prev = e;
					} else if (t != 3) {
						break;
					} else {
						st = R8(e + SLOT_POST);
						if (st >= 3) {
							rest = 1;
							break;
						}
						if (prev == 0)
							n++;
						if (st != 0) {
							uint32_t cell = R32(e + SLOT_LAST), nxt = R32(e + SLOT_FIRST), buf;

							if (prev == 0) {
								R32(q + TXQ_FIRST) = R32(cell + CELL_NEXT);
							} else {
								R32(R32(prev + SLOT_LAST) + CELL_NEXT) = R32(cell + CELL_NEXT);
								if (R32(cell + CELL_NEXT) == 0)
									R32(q + TXQ_LAST) = R32(prev + SLOT_LAST);
							}
							frames_fate(e, nxt, cell);
							R32(cell + CELL_NEXT) = R32(TX_CELL_DONE);
							R32(TX_CELL_DONE) = nxt;
							sum += R16(e + SLOT_WORDS);
							c = R8(e + SLOT_FRAMES);
							R8(e + SLOT_POST) = 0;
							bytes += c;
							R32(q + TXQ_SLOT_BYTES) = R32(q + TXQ_SLOT_BYTES) - R16(e + SLOT_BYTES);
							buf = R32(e + SLOT_BUFFER);
							if (buf != 0) {
								R32(e + SLOT_BUFFER) = 0;
								R32(q + TXQ_POST_BYTES) = R32(q + TXQ_POST_BYTES) - R16(e + SLOT_BYTES);
								R32(buf + TXB_NEXT) = R32(TX_BUFFER_FREE);
								R32(TX_BUFFER_FREE) = buf;
							}
						}
					}
					i++;
					e = R32(e + SLOT_NEXT);
					if (!((int32_t)i < (int32_t)(cnt + 1)))
						break;
				}
			}
			R16(q + TXQ_SLOT_FRAMES) = R16(q + TXQ_SLOT_FRAMES) - bytes;
		} else {
			int32_t j = (int32_t)cnt - 1;

			if (j >= 0) {
				for (;;) {
					st = R8(e + SLOT_POST);
					if (st != 0) {
						s = cpsr_read();
						cpsr_write_c(s | 0xC0);
						if (st <= 2)
							R8(e + SLOT_POST) = 0;
						cpsr_write_c(s);
						if (R8(e + SLOT_POST) != 0)
							break;
						c = R32(e + SLOT_BUFFER);
						if (c != 0) {
							R32(e + SLOT_BUFFER) = 0;
							R32(q + TXQ_POST_BYTES) = R32(q + TXQ_POST_BYTES) - R16(e + SLOT_BYTES);
							R32(c + TXB_NEXT) = R32(TX_BUFFER_FREE);
							R32(TX_BUFFER_FREE) = c;
						}
					}
					j--;
					e = R32(e + SLOT_NEXT);
					if (j < 0)
						break;
				}
			}
			rest = j + 1;
			n = R8(q + TXQ_SLOT_COUNT) - rest;
			if (rest == 0) {
				bytes = R32(q + TXQ_FRAMES);
				sum = R32(q + TXQ_WORDS);
				if (bytes != 0) {
					uint32_t p = R32(q + TXQ_LAST);

					R32(p + CELL_NEXT) = R32(TX_CELL_DONE);
					R32(TX_CELL_DONE) = R32(q + TXQ_FIRST);
					R32(q + TXQ_FIRST) = 0;
					R32(q + TXQ_UNPACKED) = 0;
					R32(q + TXQ_SLOT_BYTES) = 0;
					R16(q + TXQ_SLOT_FRAMES) = 0;
					R32(q + TXQ_LOST) = R32(q + TXQ_LOST) + bytes;
					if (n != 0 && R8(q + TXQ_AMPDU_MAX) > 1 && !(R8(R32(q + TXQ_STA) + STN_ADDR) & 1)) {
						s = cpsr_read();
						cpsr_write_c(s | 0xC0);
						R8(q + TXQ_CONTROL) = R8(q + TXQ_CONTROL) | 0x80;
						cpsr_write_c(s);
					}
					blk = os_acnt_alloc(ACD_SIZE / 4);
					R8(blk + ACD_DETAIL) = k;
					R32(blk + ACD_FRAMES) = bytes;
					R16(blk + ACD_TXQ) = R16(q + TXQ_NUMBER);
					R16(blk + ACD_CLEARED_E) = 0;
					R16(blk + ACD_CODE) = 5;
				}
			}
		}
		if ((int32_t)n > 0) {
			uint32_t h, m, d;

			s = cpsr_read();
			cpsr_write_c(s | 0xC0);
			h = R8(q + TXQ_SLOT_HEAD);
			m = R8(q + TXQ_SLOT_COUNT);
			d = R8(q + TXQ_AIR_HEAD);
			h = (h + n) & 0xFF;
			m = (m - n) & 0xFF;
			R8(q + TXQ_SLOT_HEAD) = h;
			d = (d - h) & 0xFF;
			R8(q + TXQ_SLOT_COUNT) = m;
			if (d > m)
				R8(q + TXQ_AIR_HEAD) = h;
			cpsr_write_c(s);
			t = R8(q + TXQ_POSTED);
			R8(q + TXQ_POSTED) = (int32_t)t > (int32_t)n ? t - n : 0;
		}
		if (bytes != 0) {
			uint32_t o, bss;

			R32(q + TXQ_FRAMES) = R32(q + TXQ_FRAMES) - bytes;
			R32(q + TXQ_WORDS) = R32(q + TXQ_WORDS) - sum;
			o = R32(q + TXQ_STA);
			R32(o + STN_FRAMES) = R32(o + STN_FRAMES) - bytes;
			R32(o + STN_WORDS) = R32(o + STN_WORDS) - sum;
			bss = R32(q + TXQ_BSS);
			R32(bss + BSS_FRAMES) = R32(bss + BSS_FRAMES) - bytes;
			R32(bss + BSS_WORDS) = R32(bss + BSS_WORDS) - sum;
			R32(TX_HELD_FRAMES) = R32(TX_HELD_FRAMES) - bytes;
			R32(TX_HELD_WORDS) = R32(TX_HELD_WORDS) - sum;
		}
		if (rest != 0) {
			s = cpsr_read();
			cpsr_write_c(s | 0xC0);
			if (R8(q + TXQ_REAP) == 0) {
				R32(q + TXQ_REAP_NEXT) = R32(TX_REAP_LIST);
				R32(TX_REAP_LIST) = q;
			}
			if (R8(q + TXQ_REAP) < k)
				R8(q + TXQ_REAP) = k;
			cpsr_write_c(s);
		} else {
			os_mu_unit_reset((uint8_t *)(uintptr_t)q);
		}
	} while (nx != 0);
}

uint32_t os_chan_hook_empty(void);

/* stock 0x6800: a command p gives the region (halfword + 4) and a byte (+ 6), unless FLASH_LOCKED. The stock wrote them to the flash too: that function does
 * nothing in this firmware. Returns what it left in r0. */
uint32_t os_cmd_region(uint32_t p)
{
	uint32_t h, on = 0;

	if (R32(FLASH_LOCKED) != 0)
		return p;
	R8(BOARD_NOTE_18) = R8(p + 6);
	h = R16(p + 4);
	if (R16(BOARD_REGION) == h)
		return p;
	R16(BOARD_REGION) = (uint16_t)h;
	os_chan_hook_empty();
	os_chan_hook_empty();
	if (R8(BOARD_BAND) == 2) {
		h = R16(BOARD_REGION);
		on = h == 1 || h == 3 || h == 4 || h == 5;
	}
	R8(CFG_FLASH_2928) = (uint8_t)on;
	return BOARD_STATE + 0x24;
}

/* stock 0x21E8: the byte p + 4 handed to the empty function 0xD480831C, whose r0 it stays */
uint32_t os_cmd_byte4(uint32_t p)
{
	return R8(p + 4);
}

/* the end of the last copy of a node (post_list), or of another one (p = 0): one more may be posted, then the function of the node is called */
static inline uint32_t done(uint32_t p, uint32_t at)
{
	R32(DP_STATE + at)++;
	if (p == 0)
		return 0;
	return ((uint32_t (*)(uint32_t))R32(p + 4))(R32(p + 8));
}

/* stock 0x21DFC: the end of a copy of PUSH_WAITING */
uint32_t os_post_done_tx(uint32_t p)
{
	return done(p, PUSH_WAITING_LEFT - DP_STATE);
}

/* stock 0x21E24: the end of a copy of POST_WAITING */
uint32_t os_post_done_rx(uint32_t p)
{
	return done(p, POST_WAITING_LEFT - DP_STATE);
}
