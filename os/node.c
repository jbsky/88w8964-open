/* node.c - nodes of the transmit scheduler */
#include "map.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- 0xD4802588 (no node due: the scheduler queue empty or no node ready), 0xD4800414 (the 0x78-byte block STAT_TOTALS cleared, its length set,
 * copied to STAT_SINCE and from there to STAT_COPY), 0x27E64 (the word 0x8000B174 written back when set, the tx queue acked first when the flag DP_STATE +
 * 0x810 is set) and 0x28B58 (the station context of an entry switched on or off, interrupts masked) */

uint32_t os_node_chk(uint32_t a);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_unit_answered(uint32_t f, uint32_t miss);
uint32_t os_sta_one_stream(uint32_t h);
uint32_t os_rate_station_reset(uint32_t a, uint32_t b);

/* stock 0xD4802588: 1 when the scheduler queue (word NODES_QUEUED) is empty or no node is ready (os_node_chk(0)
 * returns 0), else 0. */
uint32_t os_node_idle(void)
{
	if (R32(NODES_QUEUED) == 0)
		return 1;
	return os_node_chk(0) == 0;
}
/* stock 0xD4800414: the block STAT_TOTALS (0x78 bytes) cleared, its first word set to 0x78, copied to STAT_SINCE, then
 * STAT_SINCE copied to STAT_COPY. */
void os_blk_reset(void)
{
	os_memset_std((uint8_t *)STAT_TOTALS, 0, 0x78);
	R32(STAT_TOTALS) = 0x78;
	os_memcpy((uint8_t *)STAT_SINCE, (const uint8_t *)STAT_TOTALS, 0x78);
	os_memcpy((uint8_t *)(STAT_SINCE - 0x78), (const uint8_t *)STAT_SINCE, 0x78);
}
/* stock 0x27E64: the word 0x8000B174 read (after the flag QUEUE_CURRENT); the tx queue acked (os_unit_answered(1))
 * when the flag is set; the word written back when non-zero. */
void os_txq_kick(void)
{
	uint32_t f = R32(QUEUE_CURRENT);
	uint32_t v = R32(MAC_REGS + 0x1174);

	if (f != 0)
		os_unit_answered(1, 0);
	if (v != 0)
		R32(MAC_REGS + 0x1174) = v;
}
/* stock 0x28B58: interrupts masked; mode (f & 3) == 1: the station context of the byte p + 0x18 switched off
 * (os_rate_station_reset(b, 0)) when the entry of the halfword p + 0x18 (read first) has no byte; other modes: switched on
 * (b, 1) when it has one. */
void os_sta_smps_apply(const uint8_t *p, uint32_t f)
{
	uint32_t h = *(const volatile uint16_t *)(p + 0x18);
	uint32_t s = cpsr_read();

	cpsr_write_c(s | 0xC0);
	if ((f & 3) == 1) {
		if (os_sta_one_stream(h) == 0)
			os_rate_station_reset(*(const volatile uint8_t *)(p + 0x18), 0);
	} else {
		if (os_sta_one_stream(h) != 0)
			os_rate_station_reset(*(const volatile uint8_t *)(p + 0x18), 1);
	}
	cpsr_write_c(s);
}
/* ---- the node scheduler around the table NODE_SCHED */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x2B18, 8 B: name given by os_tick */
const char s_host_2b18[8] NAMED(0x2B18) = "host";
/* 0xD4802894, 8 B: name given by os_sched */
const char s_offline_d4802894[8] NAMED(0xD4802894) = "offline";
/* 0xD48028A0, 8 B: name given by os_sched */
const char s_yielded_d48028a0[8] NAMED(0xD48028A0) = "yielded";

uint32_t os_event_set_40(void);
void os_host_irq_15(void);
uint32_t os_bank_read(uint32_t n);
uint32_t os_spectral_run_set(uint32_t x);
uint32_t os_node_done(uint32_t t);
uint32_t os_node_run(void);
uint32_t os_spectral_running(void);
uint32_t os_ring_push1(uint32_t a);
uint32_t os_ring_push2(uint32_t a);
uint32_t os_chan_switch(uint32_t a);
uint32_t os_node_pump(uint32_t a);
uint32_t os_nodes_quiet(void);
uint32_t os_nodes_wake(void);
uint32_t os_div1000(void);
uint32_t os_node_timed_out(void);
uint32_t os_event_set_10(void);
uint32_t os_trace(uint32_t a, uint32_t b);

/* the scheduler table at NODE_SCHED: byte 0 flags (bit 3 = a node is being run), word +4 count of queued nodes, word +8 the node running */
#define SCH_FLAGS 0x00

/* a node: byte +2 kind, +3 class, +4 state (2 = running), word +0 / +8 / +0xC the message, +0x14 the time it was queued, +0x20 the output slot */
#define N_KIND 0x02
#define N_CLASS 0x03
#define N_STATE 0x04
#define N_MSG0 0x00
#define N_MSG8 0x08
#define N_NOISE 0x0B		/* byte: noise of the channel, in the answer; an answer has the layout of the first 16 bytes of the node */
#define N_MSGC 0x0C
#define N_TIME 0x14
#define N_OUT 0x20

/* stock 0xD480208C: the node t is over; interrupts masked. When it was the running one, or in the state 2, the time it took goes to the load of its class, less a tenth of
 * it.
 * Its answer, in the ring of the host (N_OUT), has the layout of its first 16 bytes; the kind is written last, after the barriers. The host is told, and, when it was the
 * running node, the next one can start (event 0x40). Returns what the event service returns, or the running node when it is another one. */
uint32_t os_node_done(uint32_t t)
{
	uint32_t irq, cur, ld, w, m0, m8, mc, r;

	irq = cpsr_read();
	cpsr_write_c(irq | 0x80);
	if (R32(NODES_RUNNING) == t)
		R8(t + N_STATE) = 2;
	if (R8(t + N_STATE) == 2) {
		uint32_t cls = R8(t + N_CLASS), now = R32(CLOCK_US);

		ld = R32(LOAD_CLASS + 4 * cls);
		w = R32(t + N_TIME);
		R32(LOAD_CLASS + 4 * cls) = ld + (now - w - (uint32_t)(((uint64_t)ld * 0xCCCCCCCDu) >> 35));
	}
	m0 = R32(t + N_MSG0);
	{
		uint32_t o = R32(t + N_OUT), st = R8(t + N_STATE);

		m8 = R32(t + N_MSG8);
		mc = R32(t + N_MSGC);
		R8(o + N_CLASS) = m0 >> 24;
		o = R32(t + N_OUT);
		R8(o + N_STATE) = st;
		o = R32(t + N_OUT);
		R32(o + N_MSGC) = mc;
		o = R32(t + N_OUT);
		R16(o + N_MSG8) = m8;
		o = R32(t + N_OUT);
		R8(o + N_NOISE) = m8 >> 24;
	}
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R8(R32(t + N_OUT) + N_KIND) = m0 >> 16;
	os_host_irq_15();
	R32(NODES_QUEUED) = R32(NODES_QUEUED) - 1;
	/* stock 0x210A0: empty */
	cur = R32(NODES_RUNNING);
	r = cur;
	if (cur == t) {
		R32(NODES_RUNNING) = 0;
		R8(NODE_SCHED + SCH_FLAGS) = R8(NODE_SCHED + SCH_FLAGS) & ~8;
		r = os_event_set_40();
	}
	cpsr_write_c(irq);
	return r;
}

/* ------------------------------------------------------------------ 0xD4802194 */
#define MODE_HALF 0x566CC
#define SLOW 0xC350

/* stock 0xD4802194: the end of the node under way (NODES_RUNNING), by its kind, with the interrupts masked:
 * - 1, the visit of a channel: its noise is given (byte + 0xB); the settings are again those of the interfaces, with RADIO_AGAIN; the time of the way back
 *   goes to the statistics
 * - 1 with CFG_NOISE_FIXED: only the noise, the one imposed
 * - 4: OUT_RING_WAIT is cleared
 * Returns what os_node_done does. */
uint32_t os_node_run(void)
{
	uint32_t kind, n, irq, d, m;

	kind = R8(R32(NODES_RUNNING) + N_KIND);
	irq = cpsr_read();
	n = R32(NODES_RUNNING);
	cpsr_write_c(irq | 0x80);
	if (kind == 1) {
		if (R8(CFG_NOISE_FIXED) != 0) {
			R8(n + N_NOISE) = R8(CFG_NOISE_GIVEN);
			if (R8(BOARD_BAND) == 3)
				R16(n + N_MSG8) = R16(MODE_HALF + 0x10);
		} else {
			R8(n + N_NOISE) = os_bank_read(0x67);
			/* stock 0x20FBC: empty */
			R16(CFG_CHANNEL) = R16(CFG_CHANNEL_WANTED);
			R8(CFG_WIDTH) = R8(CFG_WIDTH_WANTED);
			R16(CFG_FLAGS) = R16(CFG_FLAGS_WANTED);
			R16(CFG_NODE_CHANNEL) = 0;
			R16(CFG_NODE_FLAGS) = 0;
			R8(CFG_NODE_WIDTH) = 0;
			/* stock 0xD480834C: empty (the bytes +0x3B8, +0x70, +0xA4 that the stock loads for it are not used) */
			R32(RADIO_AGAIN) = 1;
			/* stock 0x210B4: empty */
			d = R32(CLOCK_US);
			d -= R32(OUT_RING_LAST_RUN);
			R32(COUNT_RETURNS) = R32(COUNT_RETURNS) + 1;
			if (d < SLOW) {
				R32(COUNT_RETURNS_SHORT) = R32(COUNT_RETURNS_SHORT) + 1;
				m = R32(RETURN_SHORTEST);
				if (d < m || m == 0)
					R32(RETURN_SHORTEST) = d;
			}
		}
	} else if (kind == 4) {
		R32(OUT_RING_WAIT) = 0;
		os_spectral_run_set(0);
	}
	m = os_node_done(n);
	cpsr_write_c(irq);
	return m;
}

/* ------------------------------------------------------------------ 0xD48025B8 */
#define SCH_FLAG_FAST 0x04	/* flag byte bit 2: no extra wait before a node is due */
#define N_NEXT 0x24		/* next node of the same slot */
#define N_PRIO 0x10		/* byte: kind of a queued node, 2 = ready */
#define N_COST 0x06		/* halfword: cost of the node, 1000 ticks per unit */
#define N_KIND2 2		/* kind 2 nodes are sent on, with the extra count below */

/* stock 0xD48025B8: run the due nodes.  When the scheduler has queued nodes (word NODES_QUEUED) and a node is ready (os_node_chk(0), which is called
 * twice: the second call gives the same node), take it: the next node of its slot, or else the first ready node of a higher class, is looked ahead;
 * a node whose waiting time (now - word +0x14) is under 1000 * cost (+ 0xC350 when the flag bit 2 is clear) is only run when a != 0.  The load word of its
 * class (LOAD_TAB + 0x54) takes (now - time) - load / 10 and COUNT_NODES counts it.  The function that would take the node is not in this firmware: it stays
 * where it is.  Returns 0 always. */
uint32_t os_node_pump(uint32_t a)
{
	uint32_t n, nx, k, slack, el, irq, ld, t, cls;

	if (R32(NODES_QUEUED) == 0)
		return 0;
	if (os_node_chk(0) == 0)
		return 0;
	slack = (R8(NODE_SCHED + SCH_FLAGS) & SCH_FLAG_FAST) ? 0 : SLOW;
	n = os_node_chk(0);
	if (n == 0)
		return 0;
	while (n != 0) {
		uint32_t t0, cost;

		nx = R32(n + N_NEXT);
		if (nx == 0 || R8(nx + N_PRIO) != 2) {
			nx = 0;
			for (k = R8(n + N_CLASS) + 1; k < 5; k++) {
				nx = R32(NODE_SLOTS + 4 * k);
				if (nx != 0 && R8(nx + N_PRIO) == 2)
					break;
				nx = 0;
			}
		}
		cost = R16(n + N_COST);
		t = R32(CLOCK_US);
		t0 = R32(n + N_TIME);
		el = t - t0;
		if (el >= slack + 1000 * cost || a != 0) {
			cls = R8(n + N_CLASS);
			t = R32(CLOCK_US);
			ld = R32(LOAD_CLASS2 + 4 * cls);
			irq = cpsr_read();
			R32(LOAD_CLASS2 + 4 * cls) = ld + ((t - t0) - (uint32_t)(((uint64_t)ld * 0xCCCCCCCDu) >> 35));
			cpsr_write_c(irq | 0x80);
			cpsr_write_c(irq);
			R32(COUNT_NODES) = R32(COUNT_NODES) + 1;
		}
		n = nx;
	}
	return 0;
}
/* ------------------------------------------------------------------ 0x28B0 */
#define CATCHUP 0x177BE		/* ticks since the last catch-up above which the ROM tick is run again for every 0x3B8 missed */
#define CATCH_STEP 0x3B8
#define MISS_COUNT 0x1CC	/* STATS + 0x1CC: catch-up rounds done; + 0x1D0 their maximum; + 0x218 and + 0x104 are read below */
#define MISS_MAX 0x1D0
#define DEAD_MAGIC 0x104
#define MAGIC 0x12BEDEAD
#define STR_HOST 0x2B18		/* the string "host" in the stock image */

typedef uint32_t (*v0_t)(void);

/* stock 0x28B0: the 0x20 interrupt (system timer), handled with these dividers: the interrupt is acknowledged; when the tick service is off
 * (word STATIONS_READY is 0) the busy flag of TICK flips and, when it is then 0, the ROM tick runs; otherwise a busy flag already set is cleared and nothing
 * more happens.  Else the flag is set and the ROM tick runs.  The first divider (every call, reloaded with 20) runs the second-countdown (word TICK + 0x10, reloaded from the 1000-tick
 * counter / 20 when it reaches 0, with the byte NODE_SCHED set to 2 and event 0x40 when no node is queued), then the timeout
 * check (event 0x40 when it fires).  The second divider (every 5th of those) adds the timer words +0x830 / +0x834 to the totals at ACCT, then runs the ROM tick once
 * for every 0x3B8 ticks missed since TICK + 0x14 (at most 100 rounds, counted at STATS + 0x1CC with their maximum at + 0x1D0), sets the event 0x10, runs the
 * queue pump when the byte at NODE_SCHED is 0.  The third divider (every 10th of the second) stops when the word STATS + 0x104 holds the magic 0x12BEDEAD
 * ("host" is traced, then the stock register dump).  Returns nothing (its only caller, the interrupt dispatcher 0x2BD4, does not read r0). */
void os_tick(void)
{
	uint32_t v, now, miss, cap, rounds, busy;

	R32(REG_TIMER_CAUSE) = ~2u;
	if (R32(STATIONS_READY) == 0) {
		busy = R32(TICK_BUSY) ^ 1;
		R32(TICK_BUSY) = busy;
		if (busy == 0)
			STOCK(ROM_TIMER_INTERRUPT, v0_t)();
		return;
	}
	/* stock 0x20F7C: empty */
	if (R32(TICK_BUSY) == 1) {
		R32(TICK_BUSY) = 0;
		return;
	}
	R32(TICK_BUSY) = 1;
	STOCK(ROM_TIMER_INTERRUPT, v0_t)();
	v = R32(TICK_DIVIDERS) - 1;
	R32(TICK_DIVIDERS) = v;
	if (v != 0)
		return;
	R32(TICK_DIVIDERS) = 20;
	if (os_nodes_quiet() != 0) {
		v = R32(TICK_SECONDS) - 1;
		R32(TICK_SECONDS) = v;
		if (v == 0) {
			R32(TICK_SECONDS) = (uint32_t)((int32_t)os_div1000() / 20);
			if (STOCK(AT_NODE_IDLE, v0_t)() == 0) {
				os_nodes_wake();
				os_event_set_40();
			}
		}
	}
	if (os_node_timed_out() != 0)
		os_event_set_40();
	v = R32(TICK_DIVIDER_2) - 1;
	R32(TICK_DIVIDER_2) = v;
	if (v != 0)
		return;
	R32(TICK_DIVIDER_2) = 5;
	R32(STAT_REG_830) = R32(STAT_REG_830) + R32(MAC_REGS + 0x830);
	R32(STAT_REG_834) = R32(STAT_REG_834) + R32(MAC_REGS + 0x834);
	now = R32(CLOCK_US);
	miss = now - R32(TICK_LAST);
	if (miss >= CATCHUP) {
		cap = CATCHUP - CATCH_STEP;
		miss -= cap;
		if (miss > cap)
			miss = cap;
		rounds = 0;
		do {
			STOCK(ROM_TIMER_INTERRUPT, v0_t)();
			miss -= CATCH_STEP;
			rounds++;
		} while (miss >= CATCH_STEP);
		R32(SQRAM + MISS_COUNT) = R32(SQRAM + MISS_COUNT) + rounds;
		if (R32(SQRAM + MISS_MAX) < rounds)
			R32(SQRAM + MISS_MAX) = rounds;
	}
	R32(TICK_LAST) = now;
	os_event_set_10();
	/* stock 0x20F80: empty */
	if (os_nodes_quiet() != 0)
		os_node_pump(0);
	/* stock 0x20FD4: empty */
	v = R32(TICK_DIVIDER_3) - 1;
	R32(TICK_DIVIDER_3) = v;
	if (v != 0)
		return;
	R32(TICK_DIVIDER_3) = 10;
	if (R32(SQRAM + DEAD_MAGIC) != MAGIC)
		return;
	os_trace(STR_HOST, 0);
	STOCK(AT_GIVE_UP, v0_t)();
}

/* ------------------------------------------------------------------ 0xD48028A8 */
#define P_STATE 0x10		/* word: 1 after a node was taken */
#define P_TICKA 0x14		/* word: cleared at the end of every run */
#define P_POLL 0xE4		/* word: cleared with +0xE8 after a channel switch */
#define P_POLL2 0xE8
#define P_BEGIN 0x150
#define P_FLAGS 0x148
#define P_CLR1 0x15C
#define P_CLR2 0x160
#define STATS_LAST 0x3FC	/* STATS words: tick at the last flush; + 0x3DC nodes started, + 0x23C kind 1, + 0x244 kind 1 done (+0x254 longest), + 0x3E4 kind 2 */
#define STATS_START 0x3DC
#define STATS_K1 0x23C
#define STATS_K1DONE 0x244
#define STATS_K1MAX 0x254
#define STATS_K2 0x3E4
#define ST_IDLE 0x01		/* the byte NODE_SCHED flags */
#define ST_FIRST 0x02
#define ST_RUN 0x04
#define ST_BUSY 0x08
#define ST_WAKE 0x10
#define RING1_NOTIFY 0xCACAFF07	/* ring words of the two traces below */
#define RING1_OFFLINE 0xCACAFF08
#define RING2_BUSY 0xAA00DE00
#define STR_OFFLINE 0xD4802894	/* "offline" and "yielded" in the stock image */
#define STR_YIELDED 0xD48028A0
#define KIND_FLAGS 1		/* node kinds: 1 radio command, 2 forwarded, 4 delay, 8 timer, 0x20 notification */
#define KIND_FWD 2
#define KIND_DELAY 4
#define KIND_TIMER 8
#define KIND_NOTIFY 0x20
#define N_PEER 0x18		/* node kind 2: the peer node, whose word +0x40 points at the channel record (byte +5) */
#define N_PRM 0x04		/* node kind 1: halfword = channel (high byte), +8 word, +0xA byte */
#define N_ARG 0x08
#define N_ARGB 0x0A
#define N_HOLD 0x05
#define N_PRIO2 0x10

/* the channel switch and the clean-up that follows it, with the IRQs masked twice (stock code repeated three times) */
static inline void chan_flush(void)
{
	uint32_t a, b, v;

	a = cpsr_read();
	cpsr_write_c(a | 0x80);
	os_chan_switch(R16(CFG_CHANNEL));
	v = R32(CLOCK_US);
	b = cpsr_read();
	R32(SQRAM + STATS_LAST) = v;
	cpsr_write_c(b | 0x80);
	R32(RING_STATE + P_STATE) = 0;
	R32(RING_STATE + P_CLR1) = 0;
	R32(RING_STATE + P_POLL2) = 0;
	R32(RING_STATE + P_POLL) = 0;
	cpsr_write_c(b);
	cpsr_write_c(a);
}

/* the node n takes the next output slot: its word +0x20 gets the ring pointer P + 0xBC, which moves on by one entry (16 bytes) and wraps at the end */
static inline void ring_assign(uint32_t n)
{
	uint32_t nx;

	R32(n + N_OUT) = R32(OUT_RING_WRITE);
	nx = R32(OUT_RING_WRITE) + 0x10;
	R32(OUT_RING_WRITE) = nx;
	if (R32(OUT_RING_END) <= nx)
		R32(OUT_RING_WRITE) = R32(OUT_RING_START);
}

/* the time (in ticks) that the halfword at +8 of the node n stands for */
static inline uint32_t ms_of(uint32_t n)
{
	return R16(n + N_ARG) * 1000;
}

/* the load word of the class of the node n (LOAD_TAB + 0x54) takes the time since the node was queued, less a tenth of itself; the node is stamped */
static inline void load_account(uint32_t n)
{
	uint32_t ld, t, w, cls = R8(n + N_CLASS);

	ld = R32(LOAD_CLASS2 + 4 * cls);
	t = R32(CLOCK_US);
	w = R32(n + N_TIME);
	R32(LOAD_CLASS2 + 4 * cls) = ld + ((t - w) - (uint32_t)(((uint64_t)ld * 0xCCCCCCCDu) >> 35));
	R32(n + N_TIME) = R32(CLOCK_US);
}

/* the node n of kind 1 (radio command): its parameters go to the radio state RADIO, the channel is switched when it changed, the time it took is
 * accounted; the node that was taken (the running one, word NODES_RUNNING) then gets its message copied to its output slot.  Ends with the deadline
 * word of the running node. */
static inline void kind1(uint32_t n)
{
	uint32_t ch, b, h, run, v, o, out, m0, mc, d, t0, t1;

	ch = (R16(n + N_PRM) >> 8) & 0xFF;
	h = R32(n + N_ARG);
	R16(CFG_NODE_CHANNEL) = ch;
	b = R8(n + N_ARGB);
	v = h >> 24;
	R8(CFG_NODE_WIDTH) = b;
	R16(CFG_NODE_FLAGS) = v;
	R8(RING_STATE + P_FLAGS) = 3;
	R32(SQRAM + STATS_K1) = R32(SQRAM + STATS_K1) + 1;
	R32(RING_STATE + P_BEGIN) = R32(CLOCK_US);
	run = R32(NODES_RUNNING);
	R16(CFG_CHANNEL) = ch;
	R8(CFG_WIDTH) = b;
	R16(CFG_FLAGS) = v;
	R32(RADIO_AGAIN) = 1;
	if (R16(CFG_CHANNEL_SET) != ch || R8(CFG_WIDTH_SET) != 0) {
		R8(CFG_OFFCHAN) = 1;
		os_chan_switch(ch);
		R8(CFG_OFFCHAN) = 0;
	}
	R8(RING_STATE + P_FLAGS) = (R8(RING_STATE + P_FLAGS) & ~2) | 4;
	t0 = R32(CLOCK_US);
	t1 = R32(CLOCK_US);
	d = R32(RING_STATE + P_BEGIN);
	R32(OUT_RING_LAST_RUN) = t1;
	R32(SQRAM + STATS_K1DONE) = R32(SQRAM + STATS_K1DONE) + 1;
	d = t0 - d;
	if (R32(SQRAM + STATS_K1MAX) < d)
		R32(SQRAM + STATS_K1MAX) = d;
	if (R8(CFG_NOISE_FIXED) != 0) {
		o = cpsr_read();
		cpsr_write_c(o | 0x80);
		/* stock 0x210B4: empty */
		cpsr_write_c(o);
		R32(RING_STATE + P_STATE) = 0;
		if (R8(BOARD_BAND) == 3)
			R32(MODE_HALF + 0x10) = 0;
	}
	o = cpsr_read();
	out = R32(run + N_OUT);
	m0 = R32(run + N_MSG0);
	mc = R32(run + N_MSGC);
	cpsr_write_c(o | 0x80);
	R8(out + N_CLASS) = m0 >> 24;
	R32(out + N_MSGC) = mc;
	R8(run + N_STATE) = 8;
	R8(out + N_STATE) = 8;
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R8(out + N_KIND) = m0 >> 16;
	ring_assign(run);
	cpsr_write_c(o);
	os_host_irq_15();
	R32(NODE_DEADLINE) = R32(OUT_RING_LAST_RUN) + ms_of(run);
}

/* the node n of kind 2: when the channel record of its peer (byte +5 of the record at peer + 0x40) differs from the radio's, switch; then the 64-bit
 * latch (counter and latch word read as os_latch_read does) is stored in the peer, with the IRQs masked */
static inline void kind2(uint32_t n, uint32_t peer)
{
	uint32_t ch, o, lo, hi, a, b;

	ch = R8(R32(peer + 0x40) + 5);
	if (R16(CFG_CHANNEL_SET) != ch || R8(CFG_WIDTH_SET) != 0) {
		R8(CFG_OFFCHAN) = 1;
		os_chan_switch(ch);
		R8(CFG_OFFCHAN) = 0;
	}
	o = cpsr_read();
	cpsr_write_c(o | 0x80);
	a = R32(REG_CLOCK_HIGH);
	lo = R32(CLOCK_US);
	b = R32(REG_CLOCK_HIGH);
	hi = a;
	if (a != b) {
		hi = R32(REG_CLOCK_HIGH);
		lo = R32(CLOCK_US);
	}
	R32(peer + 0x54) = lo;
	R32(peer + 0x58) = hi;
	/* stock 0x210B0: empty */
	cpsr_write_c(o);
	R32(SQRAM + STATS_K2) = R32(SQRAM + STATS_K2) + 1;
}

/* stock 0xD48028A8: one step of the node scheduler, run from the event loop (event bit 0x40).  The byte NODE_SCHED holds the state.
 * - bit 4 (0x10): clear it and run os_node_run.  A node already running (word NODES_RUNNING): nothing.
 * - a wait request (word P + 0x158) is moved to the wait word P + 0x154 and the state reset (stock 0xD4808300) when no command is in progress (P + 8) and
 *   os_spectral_running is not negative; when a wait is already held, or the word is 1, the system is stopped ("offline" / "yielded" traced, stock 0x16C).
 * - idle (bit 1 of the byte): run the pump with 1; with no node queued, the byte is cleared and, when it had bit 4, the channel state is flushed.
 * - first (bit 2) or the radio flag with a clear byte: the byte becomes 2 (a command is in progress) or 4 (stamped with the tick), the state word 1.
 * - then, unless a wait is held: a busy byte (bit 8) only logs; bit 4 starts a node (os_node_chk(1)) when one is queued and its
 *   waiting time + 1000 * its cost (kind 2 nodes: 0) is over the limit (word +0x14), or the radio flag is set; else the pump runs with 0 and the
 *   channel state is flushed.  The node gets its output slot from the ring, is accounted, and handled by its kind: 1 radio command (parameters to the radio
 *   state, channel switch, message to its slot, deadline), 2 forwarded (latch stored in the peer), 4 delay, 8 timer, others of class 0: os_node_run.
 * Returns nothing (its only caller, the event dispatcher at 0x1738, does not read r0).  The stock saves and restores r12. */
void os_sched(void)
{
	uint32_t f, w, r5, o, n, kind, cost, peer;

	f = R8(NODE_SCHED + SCH_FLAGS);
	if (f & ST_WAKE) {
		R8(NODE_SCHED + SCH_FLAGS) = f & ~ST_WAKE;
		os_node_run();
		return;
	}
	if (R32(NODES_RUNNING) != 0)
		return;
	w = R32(OUT_RING_WAIT_NEXT);
	if (w != 0) {
		if (R32(OUT_RING_BUSY) != 0)
			return;
		r5 = os_spectral_running();
		if ((int32_t)r5 < 0)
			return;
		if (R32(OUT_RING_WAIT) != 0) {
			if (r5 != 0)
				return;
			os_ring_push1(RING1_OFFLINE);
			os_trace(STR_OFFLINE, R32(OUT_RING_WAIT));
			STOCK(AT_GIVE_UP, v0_t)();
			return;
		}
		if (r5 == 1) {
			os_ring_push1(RING1_NOTIFY);
			os_trace(STR_YIELDED, r5);
			STOCK(AT_GIVE_UP, v0_t)();
		}
		w = R32(OUT_RING_WAIT_NEXT);
		R32(RING_STATE + P_CLR2) = 0;
		R32(RING_STATE + P_CLR1) = 0;
		R32(OUT_RING_WAIT) = w;
		R32(OUT_RING_WAIT_NEXT) = 0;
		os_spectral_run_set(1);
		STOCK(AT_SPECTRAL_STOP, v0_t)();
		return;
	}
	if (f & ST_IDLE) {
		os_node_pump(1);
		if (R32(NODES_QUEUED) != 0)
			return;
		f = R8(NODE_SCHED + SCH_FLAGS);
		R8(NODE_SCHED + SCH_FLAGS) = 0;
		if (f & ST_RUN)
			chan_flush();
		return;
	}
	if ((f & ST_FIRST) || (R8(CFG_NOISE_FIXED) != 0 && f == 0)) {
		o = cpsr_read();
		cpsr_write_c(o | 0x80);
		if (R32(RING_STATE + P_STATE) == 0)
			R32(RING_STATE + P_STATE) = 1;
		if (R32(OUT_RING_BUSY) != 0) {
			R8(NODE_SCHED + SCH_FLAGS) = ST_FIRST;
			cpsr_write_c(o);
			return;
		}
		R8(NODE_SCHED + SCH_FLAGS) = ST_RUN;
		R32(NODE_START_TICK) = R32(CLOCK_US);
		cpsr_write_c(o);
	}
	if (R32(OUT_RING_WAIT) != 0)
		return;
	f = R8(NODE_SCHED + SCH_FLAGS);
	if (f & ST_BUSY) {
		os_ring_push2(RING2_BUSY);
		return;
	}
	if (!(f & ST_RUN)) {
		if (R32(OUT_RING_BUSY) != 0)
			return;
		chan_flush();
		return;
	}
	n = 0;
	if (R32(NODES_QUEUED) != 0)
		n = os_node_chk(0);
	if (n != 0 && R8(CFG_NOISE_FIXED) == 0) {
		cost = 0;
		n = os_node_chk(0);
		if (R8(n + N_KIND) != 2)
			cost = ms_of(n);
		if (R32(CLOCK_US) - R32(NODE_START_TICK) + cost > R32(NODE_WAIT))
			n = 0;
	}
	if (n == 0) {
		os_node_pump(0);
		R8(NODE_SCHED + SCH_FLAGS) = 0;
		chan_flush();
		return;
	}
	n = os_node_chk(1);
	R32(NODES_RUNNING) = n;
	R8(NODE_SCHED + SCH_FLAGS) = R8(NODE_SCHED + SCH_FLAGS) | ST_BUSY;
	o = cpsr_read();
	R32(RING_STATE + P_STATE) = 1;
	cpsr_write_c(o | 0x80);
	ring_assign(n);
	cpsr_write_c(o);
	load_account(n);
	R32(SQRAM + STATS_START) = R32(SQRAM + STATS_START) + 1;
	kind = R8(n + N_KIND);
	if (kind == KIND_FLAGS) {
		kind1(n);
	} else if (kind == KIND_FWD) {
		peer = R32(n + N_PEER);
		if (peer != 0)
			kind2(n, peer);
	} else if (kind == KIND_DELAY) {
		R32(OUT_RING_WAIT_NEXT) = ms_of(n);
		/* stock 0xD4805454: empty */
	} else if (kind == KIND_TIMER) {
		w = R32(CLOCK_US);
		R32(OUT_RING_LAST_RUN) = w;
		R32(NODE_DEADLINE) = w + ms_of(R32(NODES_RUNNING));
	} else if (R8(n + N_CLASS) == 0) {
		/* a kind 0x20 node also reads its byte +5 for the empty stock 0x210A8 */
		os_node_run();
	}
	R32(RING_STATE + P_TICKA) = 0;
}
