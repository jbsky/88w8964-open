/* ring_reap.c - stock 88W8964 ARM functions rewritten in C: the end of a unit 0x32624 and the start of the next ones on a hardware queue 0x2FB88. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x48760, 8 B: 3 halfwords: the local address put in every frame */
const uint16_t local_addr_48760[4] NAMED(0x48760) = {
	0xFFFF, 0xFFFF, 0xFFFF, 0x0000
};


#define QUEUES 8	/* transmit queues of a station */

void os_req_start(uint32_t hwq);
uint32_t os_req(uint32_t a);
void os_tx_build(uint32_t hwq, uint32_t q, uint32_t mu, uint32_t flags, uint32_t rec);

/* the queue c joins the list that os_dp_queue goes through */
static inline void sched_push(uint32_t c)
{
	R32(c + TXQ_REAP_NEXT) = R32(TX_REAP_LIST);
	R32(TX_REAP_LIST) = c;
}

/* the queue p gives back everything, and so does each queue of its station that holds frames and allows thr tries or fewer */
static void wake(uint32_t p, uint32_t thr)
{
	uint32_t owner, q, i;

	if (R8(p + TXQ_REAP) == 0)
		sched_push(p);
	owner = R32(p + TXQ_STA);
	if (R8(p + TXQ_REAP) < 2)
		R8(p + TXQ_REAP) = 4;
	q = R32(owner + STN_QUEUES);
	for (i = 0; i < QUEUES; i++, q += TXQ_SIZE) {
		uint32_t st;

		if (R32(q + TXQ_FRAMES) == 0)
			continue;
		st = R8(q + TXQ_REAP);
		if (st >= 2 || thr < R8(q + TXQ_TRIES_MAX))
			continue;
		if (st == 0)
			sched_push(q);
		R8(q + TXQ_REAP) = 2;
	}
}

/* stock 0x27E94 (entered in the middle of 0x27E64, only from 0x32624): the software cause bit 19 noted in EVENTS_LEFT_A and the interrupt 1 raised */
static void queue_kick(void)
{
	R32(EVENTS_LEFT_A) |= 0x80000;
	R32(REG_INTR_SOFT) = 2;
}

/* stock 0x32624: the unit of queue p that was on the air is done.  Takes p off its hardware queue, counts the finished slots, asks for more tries or
 * gives up, closes the service period of a station that sleeps, files the report, then starts what follows on the hardware queue.  When p is not the
 * queue on the air, only a counter moves.  Nothing is returned (no caller reads r0). */
void os_ring_reap(uint32_t p)
{
	uint32_t hwq = R32(p + TXQ_HWQ), left, done = 0, e, owner, flag;

	if (R32(hwq + HWQ_ON_AIR) != p) {
		R32(STAT_UNIT_BAD) = R32(STAT_UNIT_BAD) + 1;
		queue_kick();
		return;
	}
	R32(hwq + HWQ_TIME) = R32(CLOCK_US);
	R32(hwq + HWQ_ON_AIR) = R32(hwq + HWQ_BEHIND);
	R32(hwq + HWQ_BEHIND) = 0;
	R32(p + TXQ_HWQ) = 0;

	left = (R8(p + TXQ_SLOT_HEAD) + R8(p + TXQ_SLOT_COUNT) - R8(p + TXQ_AIR_HEAD)) & 0xFF;
	e = p + TXQ_SLOTS + (R8(p + TXQ_AIR_HEAD) & 0x7F) * SLOT_SIZE;
	/* skip the slots that are finished, stop at the first one that has tries left */
	for (; left != 0; left--) {
		uint32_t lim, thr;

		if (R8(e + SLOT_STATE) == 3) {
			e = R32(e + SLOT_NEXT);
			done++;
			continue;
		}
		thr = R8(e + SLOT_TRIES);
		lim = (R8(e + SLOT_FLAGS) & 1) ? R8(R32(e + SLOT_FIRST) + CELL_TRIES_MAX) : R8(p + TXQ_TRIES_MAX);
		if (thr < lim)
			break;
		if (R8(p + TXQ_MODE) & 1) {
			wake(p, thr);
			break;
		}
		/* give up the slots that went out with it */
		for (; left != 0; left--) {
			uint32_t st = R8(e + SLOT_STATE);

			if (st < 2)
				break;
			if (st == 2) {
				R32(p + TXQ_LOST) = R32(p + TXQ_LOST) + R8(e + SLOT_FRAMES);
				R8(e + SLOT_STATE) = 3;
			}
			done++;
			e = R32(e + SLOT_NEXT);
		}
		break;
	}

	if (R8(p + TXQ_BAR_TRIES) >= R8(p + TXQ_TRIES_MAX)) {
		if (R8(p + TXQ_MODE) & 1)
			wake(p, R8(p + TXQ_BAR_TRIES));
		R8(p + TXQ_BAR_TRIES) = 0;
		R8(p + TXQ_CONTROL) = R8(p + TXQ_CONTROL) & ~0x80;
	}

	R8(p + TXQ_AIR_HEAD) = R8(p + TXQ_AIR_HEAD) + done;
	owner = R32(p + TXQ_STA);
	/* a queue of no station: the stock reads the byte 0x10C of its own code, a 0 */
	if (owner != 0 && R8(owner + STN_SERVICE_LEFT) != 0 && !(R8(p + TXQ_MODE) & 8)) {
		uint32_t fl = R16(p + TXQ_AIR_FLAGS);

		if (fl & 0x100) {
			R8(owner + STN_SERVICE_TRIES) = 0;
			R8(owner + STN_SERVICE_LEFT) = R8(owner + STN_SERVICE_LEFT) - 1;
		} else {
			R8(owner + STN_SERVICE_TRIES) = R8(owner + STN_SERVICE_TRIES) + ((fl & 0x40) ? 2 : 1);
		}
	}

	if (R32(p + TXQ_NOTE) != 0) {
		uint32_t note = R32(p + TXQ_NOTE), fl = R16(p + TXQ_AIR_FLAGS);

		R32(p + TXQ_NOTE) = 0;
		if (fl & ~0x7F7Fu) {
			R32(note + NOTE_NEXT) = R32(REQ_FREE);
			R32(REQ_FREE) = note;
		} else {
			uint32_t last;

			R16(note + NOTE_AIR_FLAGS) = fl;
			R32(note + NOTE_NEXT) = 0;
			last = R32(REQ_DONE_LAST);
			if (last != 0)
				R32(last + NOTE_NEXT) = note;
			else
				R32(REQ_DONE_FIRST) = note;
			R32(REQ_DONE_LAST) = note;
			if (R16(p + TXQ_AIR_FLAGS) & 0x300)
				R8(owner + STN_NOTE_AGE) = 0;
			else if (R8(owner + STN_NOTE_AGE) != 0xFF)
				R8(owner + STN_NOTE_AGE) = R8(owner + STN_NOTE_AGE) + 1;
		}
	}

	if (done != 0 && R8(p + TXQ_REAP) == 0) {
		R8(p + TXQ_REAP) = 1;
		sched_push(p);
	}

	flag = R8(p + TXQ_AIR_BIT);
	if (flag == 0x80)
		return;
	R8(hwq + HWQ_DONE) = R8(hwq + HWQ_DONE) | flag;
	R16(QUEUES_FINISHED) = R16(QUEUES_FINISHED) | R16(hwq + HWQ_BIT);
	os_req_start(hwq);
}

/* ------------------------------------------------------------------ 0x2FB88 */
#define LAST_LEVEL 0x48824u	/* byte: level of the last frame built */
#define LOCAL_ADDR 0x48760u	/* 3 halfwords: the local address put in every frame */
#define NEW_RATE_AGE 10000	/* microseconds: a rate changed and the sounding is older than this: it is done again */

#define STREAMS_LESS_1(rec) ((R16((rec) + RTE_CODE) >> 8) & 3)	/* spatial streams of a rate (RTE), less one */

/* the queue c can take part in a MU transmission: on no hardware queue, nothing to give back, no control frame to send, its station awake */
static inline uint32_t member_free(uint32_t c)
{
	return c != 0 && R32(c + TXQ_HWQ) == 0 && R8(c + TXQ_REAP) < 2 && R8(c + TXQ_CONTROL) == 0 && R8(R32(c + TXQ_STA) + STN_SLEEP) == 0;
}

/* the transmission of the port is given up (the hardware queue goes on with its next unit); forget: what the port was loaded with is no longer good */
static void mu_given_up(uint32_t hwq, uint32_t port, uint32_t forget)
{
	uint32_t idx, bit;

	if (forget)
		R8(port + MUP_MEMBERS) = 0;
	R16(hwq + HWQ_WAKE) = 0;
	R32(port + MUP_SENDS) = 0;
	idx = R8(hwq + HWQ_STARTED);
	R8(hwq + HWQ_STARTED) = idx + 1;
	bit = 1u << (idx & 3);
	R8(hwq + HWQ_TO_START) = R8(hwq + HWQ_TO_START) - bit;
	R8(hwq + HWQ_DONE) = bit | R8(hwq + HWQ_DONE);
	R16(QUEUES_FINISHED) = R16(hwq + HWQ_BIT) | R16(QUEUES_FINISHED);
}

/* the unit of the queue q is refused, bit = its place in the hardware queue */
static void queue_refused(uint32_t hwq, uint32_t q, uint32_t bit)
{
	R8(hwq + HWQ_DONE) = R8(hwq + HWQ_DONE) | bit;
	R16(QUEUES_FINISHED) = R16(hwq + HWQ_BIT) | R16(QUEUES_FINISHED);
	R8(q + TXQ_CONTROL) = R8(q + TXQ_CONTROL) & ~0x40;
}

/* take a slot for a frame built here and give it to the queue user; 0 when none is left */
static uint32_t take_block(uint32_t user, uint32_t counter)
{
	uint32_t blk = R32(PKT_FREE), buf;

	if (blk == 0)
		return 0;
	R32(PKT_FREE) = R32(blk + SLOT_NEXT);
	R32(user + TXQ_PKT) = blk;
	R32(blk + SLOT_TXQ) = user;
	R8(blk + SLOT_STATE) = 2;
	buf = R32(blk + SLOT_BUFFER);
	if (R32(buf + TXB_FRAME) < SQRAM)
		R32(DP_STATS + counter) = R32(DP_STATS + counter) + 1;
	R16(blk + SLOT_FC_BITS) = 0;
	return blk;
}

/* copy the three halfwords at src to dst */
static inline void copy3(uint32_t dst, uint32_t src)
{
	R16(dst) = R16(src);
	R16(dst + 2) = R16(src + 2);
	R16(dst + 4) = R16(src + 4);
}

/* append the two bytes (little endian) of v to the frame at cur */
static inline uint32_t put16(uint32_t cur, uint32_t v)
{
	R8(cur) = v;
	R8(cur + 1) = v >> 8;
	return cur + 2;
}

#define DIRECT_STOP 0
#define DIRECT_NEXT 1
#define DIRECT_REFUSE 2

/* frame control bits for a station that is in a service period: bit 13 more data, bit 20 the end of the period; ~0 = it sleeps, nothing goes */
static uint32_t direct_flags(uint32_t q, uint32_t ctx)
{
	uint32_t c = R8(ctx + STN_SLEEP), flags = 0;

	if (c == 0 || (R8(q + TXQ_MODE) & 8))
		return 0;
	if (c == 1)
		return ~0u;
	if (R16(ctx + STN_AID) != 0) {
		if (R8(ctx + STN_POLL_LEVEL - 2 + c) > 1)
			flags = 0x2000;
		if (R8(ctx + STN_SERVICE_LEFT) == 1 && c == 3)
			flags |= 0x100000;
	} else if (R8(ctx + STN_SERVICE_LEFT) > 1) {
		flags = 0x2000;
	}
	return flags;
}

/* build the control frame that TXQ_CONTROL asks for: the null frame that ends a service period, or a block ack request */
static void direct_frame(uint32_t q, uint32_t ctx, uint32_t blk)
{
	uint32_t f = R32(R32(blk + SLOT_BUFFER) + TXB_FRAME);

	if (R8(q + TXQ_CONTROL) & 0x40) {
		R8(q + TXQ_CONTROL) = R8(q + TXQ_CONTROL) & ~0x40;
		R16(f + HDR_BYTES) = 0;
		R16(f + HDR_CONTROL) = (R8(ctx + STN_QOS) ? 0x80 : 0) + (R8(ctx + STN_TX_DS) << 8) + 0x48;
		R16(f + HDR_SEQ) = 0;
		copy3(f + HDR_ADDR1, ctx + STN_ADDR);
		copy3(f + HDR_ADDR2, R32(q + TXQ_BSS) + BSS_ADDR);
		copy3(f + HDR_ADDR3, ctx + STN_BSSID);
		R8(blk + SLOT_TRIES) = R8(ctx + STN_SERVICE_TRIES);
	} else {
		R16(f + HDR_BYTES) = 4;
		R16(f + HDR_CONTROL) = 0x84;
		copy3(f + HDR_ADDR1, ctx + STN_ADDR);
		copy3(f + HDR_ADDR2, R32(q + TXQ_BSS) + BSS_ADDR);
		R16(f + HDR_SIZE) = 4 + (R8(q + TXQ_TID) << 12);
		R16(f + HDR_SIZE + 2) = R8(ctx + STN_QOS) ? R16(q + TXQ_SEQ) : R16(ctx + STN_SEQ);
		if (((R8(q + TXQ_SLOT_HEAD) + R8(q + TXQ_SLOT_COUNT) - R8(q + TXQ_AIR_HEAD)) & 0xFF) != 0) {
			uint32_t d = TXQ_SLOT(q, R8(q + TXQ_AIR_HEAD));

			if (R8(d + SLOT_STATE) != 0 && !(R8(blk + SLOT_FLAGS) & 1))
				R16(f + HDR_SIZE + 2) = R16(d + SLOT_SEQ);
		}
		R8(blk + SLOT_TRIES) = R8(q + TXQ_BAR_TRIES);
		R8(q + TXQ_BAR_TRIES) = R8(q + TXQ_BAR_TRIES) + 1;
	}
	R16(blk + SLOT_BYTES) = R16(f + HDR_BYTES);
}

/* start the unit of the queue q alone, bit = its place in the hardware queue; the three DIRECT_ outcomes */
static uint32_t direct_run(uint32_t hwq, uint32_t q, uint32_t bit)
{
	uint32_t ctx, flags, c;

	if (R32(q + TXQ_HWQ) == hwq)
		return DIRECT_STOP;
	R8(hwq + HWQ_TO_START) = R8(hwq + HWQ_TO_START) - bit;
	R8(hwq + HWQ_STARTED) = R8(hwq + HWQ_STARTED) + 1;
	if (R32(q + TXQ_HWQ) != 0 || R8(q + TXQ_REAP) >= 2)
		return DIRECT_REFUSE;
	ctx = R32(q + TXQ_STA);
	flags = direct_flags(q, ctx);
	if (flags == ~0u)
		return DIRECT_REFUSE;
	if (R8(q + TXQ_CONTROL) != 0) {
		uint32_t blk = take_block(q, STAT_BLOCK_LOW_ALT - DP_STATS);

		if (blk == 0)
			return DIRECT_REFUSE;
		direct_frame(q, ctx, blk);
	}
	os_tx_build(hwq, q, 0, flags, hwq);
	R8(q + TXQ_AIR_BIT) = bit;
	if (R32(q + TXQ_HWQ) == 0)
		return DIRECT_REFUSE;
	c = R8(q + TXQ_MORE);
	if (c == 0)
		return DIRECT_NEXT;
	R8(q + TXQ_MORE) = c - 1;
	R8(hwq + HWQ_TO_START) = R8(hwq + HWQ_TO_START) + bit;
	R8(hwq + HWQ_STARTED) = R8(hwq + HWQ_STARTED) - 1;
	R8(q + TXQ_AIR_BIT) = 0;
	return DIRECT_STOP;
}

#define START_STOP 0
#define START_NEXT 1
#define REUSE_REBUILD 0x100
#define REUSE_GIVE_UP 0x200

/* the port is loaded with the group already: can it send without a new sounding?  Returns the mask of the stations that take part (at least 2), REUSE_REBUILD when it has to be
 * loaded again, REUSE_GIVE_UP when fewer than 2 can.  tbl = the entry of the rate table; sum = all the streams, minv = the least a station can receive */
static uint32_t port_reuse(uint32_t port, uint32_t mu, uint32_t grp, uint32_t tbl, uint32_t sum, uint32_t minv)
{
	uint32_t mask = 0, rates = 0, used = 0, diff;

	if (member_free(R32(mu + MUX_QUEUES))) {
		mask = 1;
		rates = STREAMS_LESS_1(R32(mu + MUX_RATES));
		used = 7;
	}
	rates = (rates << 3) & 0xFFFF;
	used = (used << 3) & 0xFFFF;
	if (member_free(R32(mu + MUX_QUEUES + 4))) {
		used += 7;
		mask |= 2;
		rates += STREAMS_LESS_1(R32(mu + MUX_RATES + 4));
	}
	rates = (rates << 3) & 0xFFFF;
	used = (used << 3) & 0xFFFF;
	if (member_free(R32(mu + MUX_QUEUES + 8))) {
		used += 7;
		mask |= 4;
		rates += STREAMS_LESS_1(R32(mu + MUX_RATES + 8));
	}
	if ((1u << mask) & 0x17)
		return REUSE_GIVE_UP;
	if (mask & ~R8(port + MUP_MEMBERS))
		return REUSE_REBUILD;
	if ((used & R16(port + MUP_STREAMS)) != rates)
		return REUSE_REBUILD;
	if (R32(port + MUP_TIME) - R32(port + MUP_LOADED) > R32(grp + MUG_LOAD_MAX))
		return REUSE_REBUILD;
	if (R8(grp + MUG_NEW_RATE) != 0 && R32(CLOCK_US) - R32(grp + MUG_SOUNDED) > NEW_RATE_AGE)
		return REUSE_REBUILD;
	diff = R32(tbl + RTE_WORD) ^ R32(port + MUP_RATE);
	if (diff & ((int32_t)minv >= (int32_t)sum ? 0xF000030u : 0xF3F0030u))
		return REUSE_REBUILD;
	return mask;
}

/* load the port with the group: its stations are sounded again, by the announcement sent on the queue that leads the transmission; the units go when the reports are in
 * (os_unit_finish).  Gives the transmission up when it cannot */
static uint32_t port_load(uint32_t hwq, uint32_t port, uint32_t mu, uint32_t grp, uint32_t tbl)
{
	uint32_t mask = 0, ctx, blk, f, cur, acc = 0, d;

	R32(port + MUP_RATE) = R32(tbl + RTE_WORD);
	R32(port + MUP_LOADED) = R32(port + MUP_TIME);
	R8(grp + MUG_NEW_RATE) = 0;
	if (R32(grp + MUG_STATIONS + 8) != 0 && R8(R32(grp + MUG_STATIONS + 8) + STN_SLEEP) == 0)
		mask = 4;
	if (R32(grp + MUG_STATIONS + 4) != 0 && R8(R32(grp + MUG_STATIONS + 4) + STN_SLEEP) == 0)
		mask |= 2;
	if (R32(grp + MUG_STATIONS) != 0 && R8(R32(grp + MUG_STATIONS) + STN_SLEEP) == 0)
		mask |= 1;
	if ((1u << mask) & 0x17) {
		mu_given_up(hwq, port, 1);
		return START_NEXT;
	}
	R8(port + MUP_MEMBERS) = mask | 0x80;
	ctx = R32(mu + MUX_LEADER);
	blk = take_block(ctx, STAT_BLOCK_LOW - DP_STATS);
	if (blk == 0) {
		mu_given_up(hwq, port, 1);
		return START_NEXT;
	}
	f = R32(R32(blk + SLOT_BUFFER) + TXB_FRAME);
	R16(f + HDR_CONTROL) = 0x54;
	copy3(f + HDR_ADDR1, LOCAL_ADDR);
	copy3(f + HDR_ADDR2, R32(ctx + TXQ_BSS) + BSS_ADDR);
	R8(f + HDR_SIZE) = R8(DP_FRAME_SEQ) << 2;
	R8(DP_FRAME_SEQ) = R8(DP_FRAME_SEQ) + 1;
	cur = f + HDR_SIZE + 1;
	if (mask & 1) {
		acc = STREAMS_LESS_1(R32(mu + MUX_RATES));
		cur = put16(cur, 0x1000 + (acc << 13) + R16(R32(grp + MUG_STATIONS) + STN_AID));
	}
	acc = (acc << 3) & 0xFFFF;
	if (mask & 2) {
		acc += STREAMS_LESS_1(R32(mu + MUX_RATES + 4));
		cur = put16(cur, 0x1000 + (acc << 13) + R16(R32(grp + MUG_STATIONS + 4) + STN_AID));
	}
	acc = (acc << 3) & 0xFFFF;
	if (mask & 4) {
		acc += STREAMS_LESS_1(R32(mu + MUX_RATES + 8));
		cur = put16(cur, 0x1000 + (acc << 13) + R16(R32(grp + MUG_STATIONS + 8) + STN_AID));
	}
	R16(port + MUP_STREAMS) = acc;
	/* the announcement counts as a try of the first slot of the leading queue */
	d = ctx + (R8(ctx + TXQ_AIR_HEAD) & 0x7F) * SLOT_SIZE;
	R8(blk + SLOT_TRIES) = R8(d + TXQ_SLOTS + SLOT_TRIES);
	d = ctx + (R8(ctx + TXQ_AIR_HEAD) & 0x7F) * SLOT_SIZE;
	R8(d + TXQ_SLOTS + SLOT_TRIES) = R8(d + TXQ_SLOTS + SLOT_TRIES) + 1;
	R16(f + HDR_BYTES) = cur - f - HDR_SIZE;
	R16(blk + SLOT_BYTES) = cur - f - HDR_SIZE;
	os_tx_build(hwq, ctx, 0, 0, hwq);
	R8(ctx + TXQ_AIR_BIT) = 0x80;
	if (R32(ctx + TXQ_HWQ) != 0)
		return START_STOP;
	mu_given_up(hwq, port, 1);
	return START_NEXT;
}

/* the port is ready: ask the MAC for it, build the units of the stations in mask, release it.  Stops when one of them went, gives the transmission up otherwise */
static uint32_t port_start(uint32_t hwq, uint32_t port, uint32_t mu, uint32_t grp, uint32_t mask)
{
	uint32_t asked = R8(port + MUP_NUMBER) ? 0x2000 : 0x1000, k, started = 0;

	R32(REG_REQUEST) = R32(REG_REQUEST) | asked;
	while (!(R32(REG_REQUEST_ACK) & asked))
		;
	R8(mu + MUX_WIDTH) = 3;
	R8(mu + MUX_SHORT_GI) = 1;
	for (k = 3; k-- > 0;) {
		uint32_t st, v;

		if (!(R8(port + MUP_MEMBERS) & (1u << k)))
			continue;
		st = R32(grp + MUG_STATIONS + 4 * k);
		v = (R8(R32(st + STN_MU_RATE)) >> 4) & 3;
		if (v < R8(mu + MUX_WIDTH))
			R8(mu + MUX_WIDTH) = v;
		v = (R8(R32(st + STN_MU_RATE)) >> 6) & 1;
		if (v < R8(mu + MUX_SHORT_GI))
			R8(mu + MUX_SHORT_GI) = v;
	}
	for (k = 3; k-- > 0;) {
		uint32_t m;

		if (!(mask & (1u << k)))
			continue;
		m = R32(mu + MUX_QUEUES + 4 * k);
		R8(LAST_LEVEL) = R8(mu + MUX_WIDTH);
		os_tx_build(R32(port + MUP_HWQS) + (k << 6), m, mu, 0, hwq);
		R8(m + TXQ_AIR_BIT) = 0x80;
		if (R32(m + TXQ_HWQ) != 0)
			started++;
	}
	os_req(R8(port + MUP_NUMBER));
	R32(REG_REQUEST) = R32(REG_REQUEST) & ~asked;
	if (started == 0) {
		mu_given_up(hwq, port, 0);
		return START_NEXT;
	}
	R32(hwq + HWQ_TIME) = R32(port + MUP_TIME);
	return START_STOP;
}

/* start a MU transmission: picks the port, works out the rate from those of the stations, then sends at once or loads the port first */
static uint32_t start_group(uint32_t hwq, uint32_t mu)
{
	uint32_t grp, port, old, k, tbl, mask;
	uint32_t minv = 4, sum = 0, lvl = 0, rec = 0, last = 1, last_hi = 0;

	if (R32(hwq + HWQ_ON_AIR) != 0)
		return START_STOP;
	grp = R32(mu + MUX_GROUP);
	port = R32(grp + MUG_PORT);
	if (port == 0) {
		port = SPARE_UNIT_0;
		if (R32(port + MUP_SIZE + MUP_GROUP) == 0 || (R32(port + MUP_GROUP) != 0 && (int32_t)(R32(port + MUP_TIME) - R32(port + MUP_SIZE + MUP_TIME)) >= 0))
			port += MUP_SIZE;
	}
	if (R32(port + MUP_SENDS) != 0) {
		uint32_t owner = R32(R32(port + MUP_SENDS) + MUX_HWQ);

		R16(owner + HWQ_WAKE) = R16(hwq + HWQ_BIT) | R16(owner + HWQ_WAKE);
		return START_STOP;
	}
	R16(hwq + HWQ_WAKE) = R16(hwq + HWQ_BIT);
	R32(port + MUP_SENDS) = mu;
	R32(port + MUP_TIME) = R32(CLOCK_US);
	for (k = 3; k-- > 0;) {
		uint32_t m = R32(grp + MUG_STATIONS + 4 * k);

		if (m != 0) {
			uint32_t limit, w;

			rec = R32(grp + MUG_RATES + 4 * k);
			if (!(R8(m + STN_FLAGS) & 0x80)) {
				limit = R8(m + STN_STREAMS);
			} else {
				limit = 1;
				if (R16(rec + RTE_CODE) & 0x300)
					rec -= 40 * RTE_SIZE;		/* RATES_VHT: the same with a stream less */
			}
			w = R16(rec + RTE_CODE);
			last = ((w >> 8) & 3) + 1;
			last_hi = (w >> 4) & 0xF;
			if (R32(mu + MUX_QUEUES + 4 * k) != 0) {
				sum += last;
				if ((int32_t)lvl < (int32_t)last_hi)
					lvl = last_hi;
				if ((int32_t)minv > (int32_t)limit)
					minv = limit;
			}
		}
		R32(mu + MUX_RATES + 4 * k) = rec;
	}
	R8(mu + MUX_STREAMS) = sum;
	if ((int32_t)sum > (int32_t)minv)
		lvl = 9;
	tbl = rec + (((sum - last) * 5) << 8) + ((lvl - last_hi) << 7);		/* the rate of all the streams, at the highest MCS: 40 entries a stream, 4 a MCS */
	R32(mu + MUX_RATE) = R32(tbl + RTE_WORD) & 0xF3F0000;
	old = R32(port + MUP_GROUP);
	if (old == grp) {
		mask = port_reuse(port, mu, grp, tbl, sum, minv);
		if (mask == REUSE_GIVE_UP) {
			mu_given_up(hwq, port, 0);
			return START_NEXT;
		}
		if (mask != REUSE_REBUILD)
			return port_start(hwq, port, mu, grp, mask);
	} else {
		if (old != 0)
			R32(old + MUG_PORT) = 0;
		R32(port + MUP_GROUP) = grp;
		R32(grp + MUG_PORT) = port;
	}
	return port_load(hwq, port, mu, grp, tbl);
}

/* stock 0x2FB88: starts the units that are filled, in their order, until one is on the air behind another or a MU transmission is under way: a unit goes alone or is a MU
 * transmission.  Nothing is returned (no caller reads r0). */
void os_req_start(uint32_t hwq)
{
	if ((R16(QUEUES_ENABLED) & R16(hwq + HWQ_BIT)) == 0)
		return;
	for (;;) {
		uint32_t idx, bit, c, mu, res;

		if (R32(hwq + HWQ_BEHIND) != 0 || R16(hwq + HWQ_WAKE) != 0)
			return;
		idx = R8(hwq + HWQ_STARTED);
		bit = 1u << (idx & 3);
		c = R32(hwq + HWQ_UNITS + 4 * (idx & 3));
		if (!(R8(hwq + HWQ_TO_START) & bit))
			return;
		mu = R32(c + TXQ_MU_UNIT);
		if (mu != 0) {
			res = start_group(hwq, mu);
		} else {
			res = direct_run(hwq, c, bit);
			if (res == DIRECT_REFUSE) {
				queue_refused(hwq, c, bit);
				res = START_NEXT;
			}
		}
		if (res == START_STOP)
			return;
	}
}
