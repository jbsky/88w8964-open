/* tx_sched_pass.c - stock 88W8964 ARM function rewritten in C: 0x30FB4, the pass of the transmit scheduler (task newdp_dma_process).
 *
 * A frame of the host waits as a cell in the transmit queue of its station and traffic class (TXQ).  The level of a queue says how many units (A-MPDU) it can make: a queue
 * below it joins a ready list, each hardware queue (HWQ) serves its lists in their order and takes two units ahead, which are filled (os_tx_fill_ring), posted to the
 * packet memory, started (os_req_start) and finished (os_ring_reap).  The records are described in records.h. */
#include "map.h"
#include "records.h"
#include "rules.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x4882D, 8 B: byte order table, 8 entries */
const uint8_t order8_4882d[8] NAMED(0x4882D) = {
	0x01, 0x02, 0x00, 0x03, 0x04, 0x05, 0x06, 0x07
};

void os_req_start(uint32_t r);
void os_sta_level_set(uint32_t s, uint32_t x);
void os_queue_sort(uint32_t q, uint32_t go);
uint32_t os_tx_fill_ring(uint32_t f, uint32_t a);
uint32_t os_queues_limit_rate(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_scale(const uint32_t *p, uint32_t a, uint32_t sel);
uint32_t os_mu_unit_reset(uint8_t *p);
uint32_t os_mu_unit_free(uint8_t *p);

#define QR(i) (QUEUE_BLOCKS + ((i) << 6))   /* the hardware queue i */
#define SIGN8 0x48825           /* signed priority bytes */
#define ORDER8 0x4882D          /* byte order table (8 entries) */

typedef uint32_t (*u1_t)(uint32_t);

static inline uint32_t top_bit(uint32_t m)
{
	return 31 - __builtin_clz(m);
}

/* the station n goes to the head of the list of its interface: the pass looks for what it can be sent while it sleeps */
static void rdy_push(uint32_t n)
{
	uint32_t t = R32(n + STN_BSS), i = t ? R8(t + BSS_NUMBER) : 0;

	R32(n + STN_READY_NEXT) = R32(BSS_READY_LISTS + (i << 2));
	i = t ? R8(t + BSS_NUMBER) : 0;
	R32(BSS_READY_LISTS + (i << 2)) = n;
}

/* the queue n (its TXQ_READY_NEXT is 0) goes to the end of the list whose first word is at h and last at h + 4 */
static void enq_tail(uint32_t h, uint32_t n)
{
	if (R32(h) != 0)
		R32(R32(h + 4) + TXQ_READY_NEXT) = n;
	else
		R32(h) = n;
	R32(h + 4) = n;
}

/* the same for a ready list, whose hardware queue has something to send from now on */
static void enq_ready(uint32_t q, uint32_t n)
{
	if (R32(q + RLIST_FIRST) == 0) {
		R32(q + RLIST_FIRST) = n;
		R16(QUEUES_READY) = R16(q + RLIST_BIT) | R16(QUEUES_READY);
	} else {
		R32(R32(q + RLIST_LAST) + TXQ_READY_NEXT) = n;
	}
	R32(q + RLIST_LAST) = n;
}

/* the queue q leaves the list of those that can give slots back (TX_RECLAIM_FIRST, TX_RECLAIM_LAST) */
static void lru_unlink(uint32_t q)
{
	uint32_t next = R32(q + TXQ_RECLAIM_NEXT), prev = R32(q + TXQ_RECLAIM_PREV);

	R32(q + TXQ_RECLAIM_NEXT) = 1;
	if (next == 0)
		R32(TX_RECLAIM_LAST) = prev;
	else
		R32(next + TXQ_RECLAIM_PREV) = prev;
	if (prev != 0)
		R32(prev + TXQ_RECLAIM_NEXT) = next;
	else
		R32(TX_RECLAIM_FIRST) = next;
}

/* Section 1 (0x30FB4), interrupts off: the hardware queues enabled or disabled lately.  One that is enabled starts what is ready; one that is disabled stays in
 * QUEUES_SWITCHED as long as something of it is on the air: the visit of another channel waits for the mask to be empty. */
static void sec_requests(void)
{
	uint32_t m = R16(QUEUES_SWITCHED), s, r4, q, r0;

	if (m == 0)
		return;
	s = cpsr_read();
	cpsr_write_c(s | 0xC0);
	r4 = R16(QUEUES_ENABLED) & m;
	if (r4 != 0) {
		do {
			q = QR(top_bit(r4));
			if (R8(q + HWQ_TO_START) != 0 && R32(q + HWQ_BEHIND) == 0)
				os_req_start(q);
			r4 -= R16(q + HWQ_BIT);
		} while (r4 != 0);
	}
	m = R16(QUEUES_SWITCHED);
	r0 = m & ~(uint32_t)R16(QUEUES_ENABLED);
	if (r0 != 0) {
		do {
			q = QR(top_bit(r0));
			if (R32(q + HWQ_ON_AIR) != 0 || R16(q + HWQ_WAKE) != 0)
				break;
			r0 -= R16(q + HWQ_BIT);
		} while (r0 != 0);
	}
	R16(QUEUES_SWITCHED) = r0;
	cpsr_write_c(s);
}

/* Section 2 (0x31090): the frames to a group held for the stations that sleep, after a DTIM beacon: the station that stands for them (STN_SLEEP 1) gets a service of
 * STN_SERVICE_MAX frames.  One interface at a time, the cursor goes on with the next one at the next pass. */
static void sec_slots(void)
{
	uint32_t s = R8(TX_SLOT_CURSOR), n, t, k;

	if (s < 0x20) {
		for (;;) {
			R8(TX_SLOT_CURSOR) = s;
			n = R32(DTIM_WAKE + (s << 2));
			if (n != 0) {
				t = R8(TX_SLOT_CURSOR);
				R32(DTIM_WAKE + (t << 2)) = 0;
				if (R8(n + STN_SLEEP) == 1) {
					R8(n + STN_SERVICE_LEFT) = R8(n + STN_SERVICE_MAX);
					R8(n + STN_SERVICE_TRIES) = 0;
					R8(n + STN_SLEEP) = 2;
					R16(QUEUES_ACTIVE) = R16(QUEUES_ACTIVE) + 1;
					if (R32(n + STN_READY_NEXT) == 1 && R8(n + STN_AIR) == 0) {
						k = R8(TX_SLOT_CURSOR) >> 1;
						R32(n + STN_READY_NEXT) = R32(BSS_READY_LISTS + (k << 2));
						k = R8(TX_SLOT_CURSOR) >> 1;
						R32(BSS_READY_LISTS + (k << 2)) = n;
					}
				}
				break;
			}
			s += 2;
			if ((int32_t)s >= 0x20)
				break;
		}
	}
	if (R8(TX_SLOT_CURSOR) >= 0x1E)
		R8(TX_SLOT_CURSOR) = 0;
}

/* Section 3 (0x31178): frames that are too old.  A wheel of 1024 lists, one step each 4.096 ms, two at most in a pass.  A queue whose first frame is older than
 * TXQ_AGE_MAX steps gives its old frames back (TXQ_REAP 3); one whose time is still to come goes to its place in the wheel; an empty one leaves it. */
static void sec_wheel1(void)
{
	uint32_t p, n, w, k, nxt, st, d, s, t, sl;
	int32_t r7;

	p = (R32(CLOCK_US) >> 12) - R16(TX_WHEEL_POS);
	p &= 0x3FF;
	if ((int32_t)p > 2)
		r7 = 1;
	else {
		r7 = (int32_t)p - 1;
		if (r7 < 0)
			return;
	}
	do {
		k = R16(TX_WHEEL_POS);
		t = R32(TX_WHEEL);
		R16(TX_WHEEL_POS) = k + 1;
		sl = t + ((k & 0x3FF) << 2);
		n = R32(sl);
		R32(sl) = 0;
		while (n != 0) {
			st = R32(n + TXQ_FIRST);
			d = R16(n + TXQ_AGE_MAX);
			nxt = R32(n + TXQ_AGE_NEXT);
			if (st == 0 || d == 0) {
				R32(n + TXQ_AGE_NEXT) = 1;
			} else {
				w = R32(st + CELL_TIME);
				if (d > (R32(CLOCK_US) - w) >> 12) {
					t = R32(TX_WHEEL);
					sl = t + (((d + (w >> 12)) & 0x3FF) << 2);
					R32(n + TXQ_AGE_NEXT) = R32(sl);
					R32(sl) = n;
				} else {
					s = cpsr_read();
					R32(n + TXQ_AGE_NEXT) = 1;
					cpsr_write_c(s | 0xC0);
					if (R8(n + TXQ_REAP) == 0) {
						R32(n + TXQ_REAP_NEXT) = R32(TX_REAP_LIST);
						R32(TX_REAP_LIST) = n;
					}
					if (R8(n + TXQ_REAP) < 2)
						R8(n + TXQ_REAP) = 3;
					cpsr_write_c(s);
				}
			}
			n = nxt;
		}
	} while (--r7 >= 0);
}

/* Section 4 (0x31274): the units that are finished.  For each hardware queue of QUEUES_FINISHED, while the unit HWQ_FINISHED is marked in HWQ_DONE: the hardware queue
 * takes one more, the transmit queue has one unit less scheduled and filled, and its station one less on the air: when it was the last one of a station in a service, the
 * station goes back to the list of its interface.  A MU transmission does so for each of its units, then goes back to the free ones: its group is freed when that was
 * asked for, and the queues that waited for a free transmission go back to their ready lists. */
static void sec_completions(void)
{
	uint32_t m = R16(QUEUES_FINISHED), q, bit, s, r2, t, u, mu, st, x, grp, list, k, c, b;

	if (m == 0)
		return;
	do {
		q = QR(top_bit(m));
		bit = 1u << (R8(q + HWQ_FINISHED) & 3);
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		r2 = R8(q + HWQ_DONE);
		if ((r2 & bit) == 0) {
			R16(QUEUES_FINISHED) = R16(QUEUES_FINISHED) - R16(q + HWQ_BIT);
			cpsr_write_c(s);
			goto next;
		}
		r2 = (r2 - bit) & 0xFF;
		R8(q + HWQ_DONE) = r2;
		if (r2 == 0)
			R16(QUEUES_FINISHED) = R16(QUEUES_FINISHED) - R16(q + HWQ_BIT);
		cpsr_write_c(s);
		if (bit == 0)           /* never: bit is a power of two */
			goto next;
		t = R8(q + HWQ_FINISHED);
		R8(q + HWQ_FINISHED) = t + 1;
		u = R32(q + ((t & 3) << 2) + HWQ_UNITS);
		R16(QUEUES_ROOM) = R16(q + HWQ_BIT) | R16(QUEUES_ROOM);
		R8(q + HWQ_AHEAD) = R8(q + HWQ_AHEAD) - 1;
		mu = R32(u + TXQ_MU_UNIT);
		if (mu != 0) {
			for (k = 2; (int32_t)k >= 0; k--) {
				x = R32(mu + (k << 2) + MUX_QUEUES);
				if (x == 0)
					continue;
				c = R8(x + TXQ_SCHEDULED);
				b = R8(x + TXQ_MODE);
				st = R32(x + TXQ_STA);
				R32(x + TXQ_MU_UNIT) = 0;
				R8(x + TXQ_SCHEDULED) = c - 1;
				if ((b & 8) == 0) {
					r2 = (R8(st + STN_AIR) - 1) & 0xFF;
					R8(st + STN_AIR) = r2;
					if (r2 == 0 && R8(st + STN_SLEEP) >= 2 && R32(st + STN_READY_NEXT) == 1)
						rdy_push(st);
				}
				c = R8(x + TXQ_FILLED);
				r2 = R8(x + TXQ_REAP);
				R8(x + TXQ_FILLED) = c - 1;
				if (r2 == 0 && R32(x + TXQ_LEVEL_NEXT) == 1)
					os_mu_unit_reset((uint8_t *)(uintptr_t)x);
			}
			grp = R32(mu + MUX_GROUP);
			c = (R8(grp + MUG_UNDER_WAY) - 1) & 0xFF;
			R8(grp + MUG_UNDER_WAY) = c;
			if (c == 0 && R8(grp + MUG_STATE) == 2)
				os_mu_unit_free((uint8_t *)(uintptr_t)grp);
			R32(mu + MUX_NEXT) = R32(MU_GROUP_FREE);
			R32(MU_GROUP_FREE) = mu;
			while ((x = R32(MU_GROUP_WAITING)) != 0) {
				R32(MU_GROUP_WAITING) = R32(x + TXQ_READY_NEXT);
				list = R32(x + TXQ_READY_LIST);
				R32(x + TXQ_READY_NEXT) = R32(list + RLIST_FIRST);
				if (R32(list + RLIST_FIRST) == 0) {
					R32(list + RLIST_LAST) = x;
					R16(QUEUES_READY) = R16(QUEUES_READY) | R16(list + RLIST_BIT);
				}
				R32(list + RLIST_FIRST) = x;
			}
		} else {
			c = R8(u + TXQ_SCHEDULED);
			b = R8(u + TXQ_MODE);
			st = R32(u + TXQ_STA);
			R8(u + TXQ_SCHEDULED) = c - 1;
			if ((b & 8) == 0) {
				r2 = (R8(st + STN_AIR) - 1) & 0xFF;
				R8(st + STN_AIR) = r2;
				if (r2 == 0 && R8(st + STN_SLEEP) >= 2 && R32(st + STN_READY_NEXT) == 1)
					rdy_push(st);
			}
			c = R8(u + TXQ_FILLED);
			r2 = R8(u + TXQ_REAP);
			R8(u + TXQ_FILLED) = c - 1;
			if (r2 == 0 && R32(u + TXQ_LEVEL_NEXT) == 1)
				os_mu_unit_reset((uint8_t *)(uintptr_t)u);
		}
next:
		m = R16(QUEUES_FINISHED);
	} while (m != 0);
}

/* the time at which the queue w is sent even if its unit is not full: a while after the first frame came in, or after the last one, whichever is first; st = its first cell */
static uint32_t due_time(uint32_t w, uint32_t st)
{
	uint32_t a = R32(st + CELL_TIME), b, c, d;

	b = R32(TX_WAIT_FIRST);
	c = R32(R32(w + TXQ_LAST) + CELL_TIME);
	d = R32(TX_WAIT_LAST);
	a += b;
	c += d;
	if ((int32_t)(a - c) > 0)
		a = c;
	return a;
}

/* Section 5 (0x31584): units that waited long enough for more frames.  A wheel of 256 lists, one step each 256 us, seven at most in a pass.  A queue with no unit to
 * send yet gets the level 1 when due_time() has come, or goes to its place in the wheel. */
static void sec_wheel2(void)
{
	uint32_t n, k, nxt, st, tm, w, t, sl, x;
	int32_t c;

	n = ((R32(CLOCK_US) >> 8) - R8(TX_WHEEL_AGG_POS)) & 0xFF;
	if ((int32_t)n > 7)
		c = 6;
	else {
		c = (int32_t)n - 1;
		if (c < 0)
			return;
	}
	do {
		t = R32(TX_WHEEL_AGG);
		k = R16(TX_WHEEL_AGG_POS);
		R16(TX_WHEEL_AGG_POS) = k + 1;
		sl = t + ((k & 0xFF) << 2);
		w = R32(sl);
		R32(sl) = 0;
		while (w != 0) {
			nxt = R32(w + TXQ_FILL_NEXT);
			if (R8(w + TXQ_LEVEL) != 0 || (st = R32(w + TXQ_FIRST)) == 0 || R8(w + TXQ_REAP) != 0) {
				R32(w + TXQ_FILL_NEXT) = 1;
			} else {
				tm = due_time(w, st);
				x = R32(CLOCK_US);
				if ((int32_t)(tm - x) > 0) {
					sl = R32(TX_WHEEL_AGG) + (((tm >> 8) & 0xFF) << 2);
					R32(w + TXQ_FILL_NEXT) = R32(sl);
					R32(sl) = w;
				} else {
					R32(w + TXQ_FILL_NEXT) = 1;
					os_sta_level_set(w, 1);
				}
			}
			w = nxt;
		}
	} while (--c >= 0);
}

#define TX_QUIET_US	5000

/* notes the last frame of the queue n.  When the first one it holds ended a silence, it counts as having waited already: a lone frame, a ping, has nothing to gain from
 * the wait of due_time() for more.  Its time is changed, not only this pass, so that the queue still may send when its level is worked out again before the unit is made */
static void end_silence(uint32_t n)
{
	uint32_t seen = R32(n + TXQ_SEEN), first = R32(n + TXQ_FIRST);

	if (first == 0)
		return;
	R32(n + TXQ_SEEN) = R32(R32(n + TXQ_LAST) + CELL_TIME);
	if ((int32_t)(R32(first + CELL_TIME) - seen) >= TX_QUIET_US)
		R32(first + CELL_TIME) -= R32(TX_WAIT_FIRST);
}

#define FILL_STEP	16

/* step ahead1, not in the stock, which copies and encrypts the frames of the next unit while one is on the air only when the queue holds two full units.  With less, a single TCP
 * connection, it did that after the answer of the client: 5.6 us a frame, 1.4 ms for 245 frames.  Here the slots that are complete are posted as they come, FILL_STEP frames
 * at a time; the unit itself is still scheduled by its level.  Nothing for a station that sleeps or is in a MU group */
static void fill_ahead(uint32_t n)
{
	uint32_t s = R32(n + TXQ_STA), next = R32(n + TXQ_FRAMES) + FILL_STEP;

	if (R8(n + TXQ_AMPDU_MAX) == 1 || R32(s + STN_GROUP) != 0 || R8(s + STN_SLEEP) != 0)
		return;
	if (R8(n + TXQ_FILLED) == 1 && R8(n + TXQ_SCHEDULED) == 1 && R32(n + TXQ_MU_UNIT) == 0)
		os_tx_fill_ring(n, R32(s + STN_RATE) | 1);
	if (R32(n + TXQ_FULL_FRAMES) > next)
		R32(n + TXQ_FULL_FRAMES) = next;
}

/* Section 6 (0x31698): works out how many units a queue can make (TXQ_LEVEL), for those of TX_LEVEL_LIST.  r1 = the frames of a full unit, as many as TXQ_AMPDU_MAX slots
 * take; bl = its size, from the length of an A-MPDU, the slots and the time on the air (TX_DURATION_MAX) at the rate of the station.  Less than that: level 0, and the
 * queue waits in the wheel of section 5; one unit: 1; two or more: 2.  A queue with more slots posted than its units take also joins the ones that can give slots back. */
static void sec_levels(void)
{
	uint32_t n, t, p, lim, h42, kind, fp, sc, bl, r1, r2, r0, c58, ip, st, tm, x, sl;

	while ((n = R32(TX_LEVEL_LIST)) != 0) {
		R32(TX_LEVEL_LIST) = R32(n + TXQ_LEVEL_NEXT);
		R32(n + TXQ_LEVEL_NEXT) = 1;
		if (R8(n + TXQ_REAP) != 0)
			continue;
		t = R8(n + TXQ_AMPDU_MAX);
		p = R8(n + TXQ_SCHEDULED);
		lim = R8(n + TXQ_POSTED);
		if (lim > t * p && R32(n + TXQ_RECLAIM_NEXT) == 1) {
			r0 = R32(TX_RECLAIM_LAST);
			R32(n + TXQ_RECLAIM_PREV) = r0;
			R32(n + TXQ_RECLAIM_NEXT) = 0;
			if (r0 != 0)
				R32(r0 + TXQ_RECLAIM_NEXT) = n;
			else
				R32(TX_RECLAIM_FIRST) = n;
			R32(TX_RECLAIM_LAST) = n;
		}
		if (R32(n + TXQ_FRAMES) == 0) {
			R32(n + TXQ_FULL_FRAMES) = 0;
			os_sta_level_set(n, 0);
			continue;
		}
		end_silence(n);
		/* up at once, down by 1/256 of the way each time: the queue is emptied of a unit at a time */
		r0 = R32(n + TXQ_WORDS);
		r1 = R32(n + TXQ_HELD);
		R32(n + TXQ_HELD) = r0 >= r1 ? r0 : r1 - ((r1 - r0 + 255) >> 8);
		r0 = unit_bytes(n);
		h42 = R16(n + TXQ_MPDU_BYTES);
		kind = R8(n + TXQ_AMSDU_MAX);
		fp = t * h42;
		r1 = R16(TX_DURATION_MAX);
		if (r0 < fp)
			fp = r0;
		sc = os_scale((const uint32_t *)(uintptr_t)R32(R32(n + TXQ_STA) + STN_RATE), r1, 0);
		if (fp > sc)
			fp = sc;
		bl = (fp + 3) >> 2;
		if (kind == 1) {
			r1 = R16(n + TXQ_SLOT_FRAMES);
			r1 = r1 + t - R8(n + TXQ_SLOT_COUNT);
		} else {
			c58 = R8(n + TXQ_SLOT_COUNT);
			r1 = t;
			r2 = 0;
			if (c58 != 0) {
				r1 = t - c58;
				ip = TXQ_SLOT(n, R8(n + TXQ_SLOT_HEAD) + c58 - 1);
				if (R8(ip + SLOT_CLOSED) == 3) {
					r2 = kind - R8(ip + SLOT_FRAMES);
					if ((int32_t)r2 < 0)
						r2 = 0;
				}
			}
			r1 = r1 * kind + R16(n + TXQ_SLOT_FRAMES);
			r1 += r2;
		}
		r2 = R32(n + TXQ_FRAMES);
		if ((int32_t)r2 >= (int32_t)r1 || R32(n + TXQ_WORDS) >= bl) {
			r1 = t * kind + r1;
			bl <<= 1;
			if ((int32_t)r2 < (int32_t)r1 && R32(n + TXQ_WORDS) < bl) {
				R32(n + TXQ_FULL_FRAMES) = r1;
				R32(n + TXQ_FULL_WORDS) = bl;
				os_sta_level_set(n, 1);
				fill_ahead(n);
			} else {
				os_sta_level_set(n, 2);
			}
			continue;
		}
		R32(n + TXQ_FULL_FRAMES) = r1;
		R32(n + TXQ_FULL_WORDS) = bl;
		os_sta_level_set(n, 0);
		fill_ahead(n);
		if (R32(n + TXQ_FILL_NEXT) != 1)
			continue;
		if (R8(n + TXQ_LEVEL) != 0)
			continue;
		st = R32(n + TXQ_FIRST);
		if (st == 0)
			continue;
		if (R8(n + TXQ_REAP) != 0)
			continue;
		tm = due_time(n, st);
		x = R32(CLOCK_US);
		if ((int32_t)(tm - x) <= 0) {
			os_sta_level_set(n, 1);
		} else {
			sl = R32(TX_WHEEL_AGG) + (((tm >> 8) & 0xFF) << 2);
			R32(n + TXQ_FILL_NEXT) = R32(sl);
			R32(sl) = n;
		}
	}
}

/* Section 7 (0x31934): the stations that sleep and are in a service (STN_SLEEP 2 = PS-Poll or group frames, 3 = triggered service).  With nothing left to send, or after
 * three tries, the station sleeps again.  Else the first of its queues that has a unit ready (of the list for its kind of service) goes to the list of sleepers of its
 * hardware queue, or to list 11 for the frames to a group; with no unit ready, the first queue goes all the same, and ends the service (one frame left).  A queue that is giving
 * frames back makes the station wait for the next pass. */
static void sec_lists(void)
{
	uint32_t i, lst, n, nxt, v, head, w, t, c;

	for (i = 0; i < 16; i++) {
		lst = BSS_READY_LISTS + (i << 2);
		n = R32(lst);
		R32(lst) = 0;
		while (n != 0) {
			v = R8(n + STN_SLEEP);
			nxt = R32(n + STN_READY_NEXT);
			R32(n + STN_READY_NEXT) = 1;
			if (v >= 2 && R8(n + STN_AIR) == 0) {
				c = R8(n + STN_SERVICE_LEFT);
				if (c == 0 || R8(n + STN_SERVICE_TRIES) >= 3) {
					R8(n + STN_SLEEP) = 1;
					R16(QUEUES_ACTIVE) = R16(QUEUES_ACTIVE) - 1;
				} else {
					head = R32(n + STN_POLL_QUEUES - 8 + (v << 2));	/* v is 2 or 3: the second list for 3 */
					w = head;
					while (w != 0) {
						if (R8(w + TXQ_LEVEL) != 0) {
							if (R8(w + TXQ_REAP) == 0)
								goto found;
							goto requeue;
						}
						w = R32(w + TXQ_STA_NEXT);
					}
					w = head;
					if (w == 0) {
						R8(n + STN_SLEEP) = 1;
						R16(QUEUES_ACTIVE) = R16(QUEUES_ACTIVE) - 1;
						goto next;
					}
					if (R8(w + TXQ_REAP) == 0) {
						R8(n + STN_SERVICE_LEFT) = 1;
						goto found;
					}
requeue:
					R32(n + STN_READY_NEXT) = R32(lst);
					R32(lst) = n;
					goto next;
found:
					if (R32(w + TXQ_READY_NEXT) == 1) {
						t = R16(n + STN_AID) != 0 ? R32(R32(w + TXQ_READY_LIST) + RLIST_TOP) : READY_LISTS + RLIST_SIZE * 11;
						R32(w + TXQ_READY_NEXT) = 0;
						enq_ready(t, w);
					}
				}
			}
next:
			n = nxt;
		}
	}
}

/* the queue n goes in front of those that wait in the group */
static void enq_head(uint32_t grp, uint32_t n)
{
	uint32_t h = R32(grp + MUG_FIRST);

	R32(grp + MUG_FIRST) = n;
	R32(n + TXQ_READY_NEXT) = h;
	if (h == 0)
		R32(grp + MUG_LAST) = n;
}

/* the unit of the queue n is given to the hardware queue q, to be filled by section 9.  Returns 2 when q has its two units, else 0. */
static int tx_done(uint32_t q, uint32_t n)
{
	uint32_t t, v;

	R16(QUEUES_LOADED) = R16(QUEUES_LOADED) | R16(q + HWQ_BIT);
	t = R8(q + HWQ_GIVEN);
	R8(q + HWQ_GIVEN) = t + 1;
	R32(q + ((t & 3) << 2) + HWQ_UNITS) = n;
	v = (R8(q + HWQ_AHEAD) + 1) & 0xFF;
	R8(q + HWQ_AHEAD) = v;
	if (v == 2) {
		R16(QUEUES_ROOM) = R16(QUEUES_ROOM) - R16(q + HWQ_BIT);
		return 2;
	}
	return 0;
}

/* the queue q leaves that list, if it is there, once the units scheduled take every slot posted */
static void lru_trim(uint32_t q)
{
	if ((uint32_t)R8(q + TXQ_AMPDU_MAX) * R8(q + TXQ_SCHEDULED) >= R8(q + TXQ_POSTED) && R32(q + TXQ_RECLAIM_NEXT) != 1)
		lru_unlink(q);
}

/* one unit of the queue n, sent alone (0x32038): the queue goes back to a list when it has more, it has one more unit scheduled and its station one more on the air,
 * and the hardware queue q gets it.  A station that sleeps gets only what its service allows: the last frame of the service carries the end of it, a null frame when the queue is empty.  cur = the
 * list the queue was in.  Returns 0 to go on with the next queue, 2 when q is full. */
static int tx_finish(uint32_t q, uint32_t cur, uint32_t n, uint32_t s)
{
	uint32_t a, b, r0, sv, b93 = 0, fl;

	sv = R8(s + STN_SLEEP);
	if (sv != 0) {
		b93 = R8(n + TXQ_MODE);
		if ((b93 & 8) == 0)
			goto l320d4;
	}
	a = R8(n + TXQ_SCHEDULED);
	b = R8(n + TXQ_LEVEL);
	if (a >= b)
		return 0;
	if (R8(n + TXQ_REAP) != 0)
		return 0;
	fl = R8(n + TXQ_CONTROL);
	if (fl != 0 && a != 0)
		return 0;
	if ((R8(cur + RLIST_SLEEPERS) & 1) == 0)
		goto l321cc;
	R32(n + TXQ_READY_NEXT) = 0;
	enq_ready(R32(n + TXQ_READY_LIST), n);
	return 0;
l320d4:
	if (R8(s + STN_AIR) != 0)
		return 0;
	if (R32(s + STN_READY_NEXT) != 1)
		return 0;
	if ((R8(cur + RLIST_SLEEPERS) & 1) == 0)
		goto l3214c;
	if ((b93 & 4) == 0) {
		if (sv != 2)
			goto l3214c;
	} else if (sv != 3) {
		goto l3214c;
	}
	a = R8(n + TXQ_SCHEDULED);
	b = R8(n + TXQ_LEVEL);
	if (a < b && R8(n + TXQ_REAP) == 0) {
		if ((R8(n + TXQ_CELL_FLAGS) & 1) != 0 && sv == 3) {
			if (R8(s + STN_SERVICE_LEFT) != 1)
				goto l321c8;
			goto l32210;
		}
		if (R8(s + STN_POLL_LEVEL - 2 + sv) <= 1)
			R8(s + STN_SERVICE_LEFT) = 1;
		goto l321c8;
	}
	if (R8(s + STN_SERVICE_LEFT) == 1)
		goto l32210;
l3214c:
	rdy_push(s);
	return 0;
l32210:
	R8(n + TXQ_CONTROL) = R8(n + TXQ_CONTROL) | 0x40;
l321c8:
	fl = 1;
l321cc:
	r0 = (R8(n + TXQ_SCHEDULED) + 1) & 0xFF;
	b = R8(n + TXQ_LEVEL);
	R8(n + TXQ_SCHEDULED) = r0;
	if (r0 < b && fl == 0) {
		R32(n + TXQ_READY_NEXT) = 0;
		enq_tail(cur + 8, n);
	}
	if ((R8(n + TXQ_MODE) & 8) == 0)
		R8(s + STN_AIR) = R8(s + STN_AIR) + 1;
	lru_trim(n);
	return tx_done(q, n);
}

/* the queue n is taken off the ready list cur of the hardware queue q (0x31AD0..0x32318).  Its station is in no MU group: a unit goes alone (tx_finish).  Else the queue may
 * take part in a MU transmission: awake, with a unit to schedule, aggregating and with no control frame to send:
 *   - another queue of the group has its turn (hd) and a better priority: n waits at the end of the group;
 *   - n has a unit scheduled already: it waits at the head;
 *   - else a transmission is put together.  First the rates of the stations (v58: one is too low and is left out for a while; v38, v54: some have a short guard interval
 *     and some have none, those lose it), then for each of the three stations, from the last one, a queue: n itself, or the best of its eight that has a unit ready (sl: one had frames
 *     but could not: n waits at the head of the group instead).  Two stations or more: the transmission is taken, each queue has one more unit scheduled; none is free: n waits for one.
 * Returns 0 to go on with the next queue, 1 to go on with the next list (a queue that was in no list was met, and counted), 2 when q is full.
 * Quirk of the stock: sl keeps its value from one station to the next. */
static int sched_node(uint32_t q, uint32_t cur, uint32_t n)
{
	uint32_t s, grp, hd, b8d, i, w, k, v38, v50, v54, v58, sl, mu, fp, c6, cip, cfp, t, tab, b, e, base, a, y, x, z, rate;

	if (n == 1) {
		R32(COUNT_QUEUE_BASE) = R32(COUNT_QUEUE_BASE) + 1;
		return 1;
	}
	R32(cur + RLIST_FIRST) = R32(n + TXQ_READY_NEXT);
	R32(n + TXQ_READY_NEXT) = 1;
	s = R32(n + TXQ_STA);
	grp = R32(s + STN_GROUP);
	if (grp == 0)
		return tx_finish(q, cur, n, s);
	v58 = 0;
	v38 = 0;
	v54 = 0;
	hd = R32(grp + MUG_CURRENT);
	b8d = 0;
	if (R8(n + TXQ_REAP) != 0)
		goto l31ba0;
	b8d = R8(n + TXQ_SCHEDULED);
	if (b8d >= R8(n + TXQ_LEVEL) || R8(n + TXQ_AMPDU_MAX) == 1 || R8(n + TXQ_CONTROL) != 0 || R8(s + STN_SLEEP) != 0 || R8(grp + MUG_STATE) != 1)
		goto l31ba0;
	if (n != hd && hd != 0) {
		a = (int8_t)R8(SIGN8 + R8(n + TXQ_TID));
		b = (int8_t)R8(SIGN8 + R8(hd + TXQ_TID));
		if ((int32_t)a <= (int32_t)b) {
			R32(n + TXQ_READY_NEXT) = 0;
			enq_tail(grp + MUG_FIRST, n);
			return 0;
		}
	}
	if (b8d != 0)
		goto l31e78;
	mu = R32(MU_GROUP_FREE);
	sl = 0;
	v50 = 0;
	c6 = R32(RATE_RECORDS);
	cip = R32(RATE_MODE);
	cfp = R32(RATE_MU_MCS);
	for (i = 0; i < 3; i++) {
		w = R32(grp + (i << 2) + MUG_STATIONS);
		if (w == 0 || R8(w + STN_SLEEP) != 0 || R32(w + STN_FRAMES) == 0)
			continue;
		rate = R32(w + STN_MU_RATE);
		t = R8(c6 + (R16(w + STN_NUMBER) * 0x133 << 2) + RCT_SIZE + RCT_MEMBERS) == 2 ? 0 : 1;
		if (cip == 1 && ((R16(rate + RTE_WORD) >> 8) & 0xF) < cfp) {
			e = R32(w + STN_GROUP_LOW);
			a = R32(RATE_MU_LOW_MAX + (t << 2));
			R32(w + STN_GROUP_LOW) = e + 1;
			if (a < e) {
				v58 = 1;
				continue;
			}
			v58 = 0;
		} else {
			R32(w + STN_GROUP_LOW) = 0;
			v58 = 0;
		}
		if (R8(rate + RTE_WORD) & 0x40)
			v38 = (v38 | (1u << i)) & 0xFF;
		else
			v54 = 1;
	}
	for (k = 2; (int32_t)k >= 0; k--) {
		fp = mu + (k << 2);
		w = R32(grp + (k << 2) + MUG_STATIONS);
		R32(fp + MUX_QUEUES) = 0;
		if (w == 0 || R8(w + STN_SLEEP) != 0 || R32(w + STN_FRAMES) == 0 || v58 != 0)
			continue;
		if (s == w) {
			v50 = v50 + 1;
			R32(fp + MUX_QUEUES) = n;
			continue;
		}
		if (v54 != 0 && ((v38 >> k) & 1) != 0) {
			t = R32(R32(w + STN_MU_RATE));
			if (t & 0x40)
				os_queues_limit_rate(R16(w + STN_NUMBER), 1, t & ~0x40u);
		}
		base = R32(w + STN_QUEUES);
		for (i = 1, tab = 7; i < 9; i++, tab--) {
			b = R8(ORDER8 + tab);
			e = base + (((b << 2) + b + (b << 8)) << 5);
			if (R32(e + TXQ_FRAMES) == 0 || R8(e + TXQ_AMPDU_MAX) == 1 || R8(e + TXQ_CONTROL) != 0)
				continue;
			if (R8(e + TXQ_REAP) == 0 && R8(e + TXQ_SCHEDULED) == 0 && R8(e + TXQ_LEVEL) != 0) {
				v50 = v50 + 1;
				sl = 0;
				R32(fp + MUX_QUEUES) = e;
				goto nextslot;
			}
			sl = 1;
		}
		if (sl != 0)
			goto l31e78;
nextslot:
		;
	}
	if ((int32_t)v50 >= 2) {
		w = R32(mu + MUX_NEXT);
		if (w == 0) {
			R32(n + TXQ_READY_NEXT) = R32(MU_GROUP_WAITING);
			R32(MU_GROUP_WAITING) = n;
			goto l31f20;
		}
		R32(MU_GROUP_FREE) = w;
		R32(mu + MUX_LEADER) = n;
		R8(mu + MUX_ANSWERED) = 0;
		for (k = 2; (int32_t)k >= 0; k--) {
			x = R32(mu + (k << 2) + MUX_QUEUES);
			if (x == 0)
				continue;
			y = R8(x + TXQ_SCHEDULED);
			z = R8(x + TXQ_MODE);
			R32(x + TXQ_MU_UNIT) = mu;
			R8(x + TXQ_SCHEDULED) = y + 1;
			if ((z & 8) == 0) {
				y = R32(x + TXQ_STA);
				R8(y + STN_AIR) = R8(y + STN_AIR) + 1;
			}
			lru_trim(x);
		}
		R8(grp + MUG_UNDER_WAY) = R8(grp + MUG_UNDER_WAY) + 1;
		R32(mu + MUX_GROUP) = grp;
		if (R8(n + TXQ_SCHEDULED) < R8(n + TXQ_LEVEL)) {
			y = R32(n + TXQ_READY_LIST);
			R32(n + TXQ_READY_NEXT) = 0;
			enq_ready(y, n);
		}
	}
	if (R32(grp + MUG_FIRST) == 0)
		R32(grp + MUG_CURRENT) = 0;
	else
		os_queue_sort(grp, 1);
	if (R32(n + TXQ_MU_UNIT) != 0)
		return tx_done(q, n);
	return tx_finish(q, cur, n, s);
l31ba0:
	if (n == hd)
		os_queue_sort(grp, 1);
	if (R32(n + TXQ_MU_UNIT) != 0)
		return 0;
	return tx_finish(q, cur, n, s);
l31e78:
	enq_head(grp, n);
l31f20:
	R32(grp + MUG_CURRENT) = n;
	if (R8(grp + MUG_CHANGED) != 0)
		os_queue_sort(grp, 0);
	return 0;
}

/* Section 8 (0x31A70): gives units to the hardware queues that have room and something ready: their lists one after the other, the first queue of each until it is empty.
 * With no list left, the hardware queue leaves QUEUES_READY. */
static void sec_sched(void)
{
	uint32_t m = R16(QUEUES_ROOM) & R16(QUEUES_READY), q, cur, n;
	int r;

	if (m == 0)
		return;
	do {
		q = QR(top_bit(m));
		cur = R32(q + HWQ_LISTS);
		for (;;) {
			if (cur == 0) {
				R16(QUEUES_READY) = R16(QUEUES_READY) - R16(q + HWQ_BIT);
				break;
			}
			r = 0;
			while ((n = R32(cur + RLIST_FIRST)) != 0) {
				r = sched_node(q, cur, n);
				if (r != 0)
					break;
			}
			if (r == 2)
				break;
			cur = R32(cur + RLIST_NEXT);
		}
		m = R16(QUEUES_ROOM) & R16(QUEUES_READY);
	} while (m != 0);
}

/* Section 9 (0x32390): fills the units given to the hardware queues, in their order: cells are packed in slots and posted to the packet memory (os_tx_fill_ring; 0 = no
 * memory left: the whole pass stops here, MUX_WAITING keeps the queue reached).  The unit starts when its last slot is posted: that slot is tagged with the numbers of
 * the hardware queue and of the unit (SLOT_TAG, os_slot_posted), one for each queue of a MU transmission; when every slot was posted before, it starts at once. */
static void sec_done(void)
{
	uint32_t m = R16(QUEUES_LOADED), q, u, mu, grp, k, j, x, y, ip, r2, r0, s;

	if (m == 0)
		return;
	do {
		q = QR(top_bit(m));
		u = R32(q + ((R8(q + HWQ_FILLED) & 3) << 2) + HWQ_UNITS);
		mu = R32(u + TXQ_MU_UNIT);
		if (mu == 0) {
			if (os_tx_fill_ring(u, R32(R32(u + TXQ_STA) + STN_RATE)) == 0)
				return;
			y = R32(u + TXQ_LAST_POST);
			R8(u + TXQ_FILLED) = R8(u + TXQ_FILLED) + 1;
			if (y != 0) {
				R32(y + SLOT_TAG) = ((R8(q + HWQ_FILLED) & 3) << 4) + (R32(y + SLOT_TAG) << 8) + R8(q + HWQ_NUMBER);
				goto l32530;
			}
			goto l32500;
		}
		grp = R32(mu + MUX_GROUP);
		k = R8(mu + MUX_WAITING);
		if ((int32_t)k < 3) {
			do {
				x = R32(mu + (k << 2) + MUX_QUEUES);
				if (x != 0 && os_tx_fill_ring(x, R32(grp + (k << 2) + MUG_RATES)) == 0) {
					R8(mu + MUX_WAITING) = k;
					return;
				}
				k++;
			} while ((int32_t)k < 3);
		}
		R8(mu + MUX_WAITING) = 0;
		for (j = 2, r0 = 1; (int32_t)r0 < 4; r0++, j--) {
			x = R32(mu + (j << 2) + MUX_QUEUES);
			if (x == 0)
				continue;
			y = R32(x + TXQ_LAST_POST);
			ip = R8(x + TXQ_FILLED);
			R8(x + TXQ_FILLED) = ip + 1;
			if (y == 0)
				continue;
			ip = R8(q + HWQ_FILLED) & 3;
			r2 = R8(q + HWQ_NUMBER) + (ip << 4);
			R32(y + SLOT_TAG) = r2 + 0x80 + (R32(y + SLOT_TAG) << 8);
			R8(mu + MUX_WAITING) = R8(mu + MUX_WAITING) + 1;
		}
		R32(mu + MUX_HWQ) = q;
		if (R8(mu + MUX_WAITING) == 0)
			goto l32500;
		goto l32530;
l32500:
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		R8(q + HWQ_TO_START) = R8(q + HWQ_TO_START) | (1u << (R8(q + HWQ_FILLED) & 3));
		os_req_start(q);
		cpsr_write_c(s);
l32530:
		x = (R8(q + HWQ_FILLED) + 1) & 0xFF;
		R8(q + HWQ_FILLED) = x;
		if (x == R8(q + HWQ_GIVEN))
			R16(QUEUES_LOADED) = R16(QUEUES_LOADED) - R16(q + HWQ_BIT);
		m = R16(QUEUES_LOADED);
	} while (m != 0);
}

/* stock 0x30FB4 (ARM, ITCM, no argument, returns nothing): the nine sections one after the other.
 * Stock quirks kept: the pass counts of the wheels are unsigned remainders tested as signed; sched_node carries a flag from one station to the next; the count
 * TXQ_SCHEDULED it tests was read before the queue left its list; section 9 ends the whole pass when the packet memory is full; the test `r3 == 0` of 0x3130C is dead. */
void os_tx_sched_pass(void)
{
	sec_requests();
	sec_slots();
	sec_wheel1();
	sec_completions();
	sec_wheel2();
	sec_levels();
	sec_lists();
	sec_sched();
	sec_done();
}
