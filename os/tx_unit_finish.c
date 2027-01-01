/* tx_unit_finish.c - stock 88W8964 ARM functions rewritten in C: the transmit unit completion 0x32994, the transmit reset 0x282EC and
 * the management frame handler 0x349A8. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

#define RETRY_BIT 0x800

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x2880C, 16 B: name given by os_tx_reset */
const char s_txreset_state_2880c[16] NAMED(0x2880C) = "TxReset:State";
/* 0x2881C, 16 B: name given by os_tx_reset */
const char s_txreset_busy_2881c[16] NAMED(0x2881C) = "TxReset:Busy";
/* 0x32D04, 12 B: name given by os_unit_finish */
const char s_mutxdone_32d04[12] NAMED(0x32D04) = "muTxDone";

uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_req(uint32_t a);
void os_tx_build(uint32_t ring, uint32_t pkt, uint32_t sta, uint32_t flags, uint32_t rec);
void os_rx_poll(void);
void os_ring_reap(uint32_t p);
void os_req_start(uint32_t r);
void os_txq_events(uint32_t arg);

#define SYS_TIMER (CLOCK_US)	/* free running tick counter */
#define IRQ_RESET_VAL 0x9C08A882u
#define IRQ_WATCH 0x84002880u	/* the pending bits that 0x32994 acknowledges */
#define IRQ_BIT13 0x2000u	/* counted in the 64-bit word below */

#define STAT_DROPPED 0x487DCu	/* word: units dropped for a wrong mode */
#define LAST_LEVEL 0x48824u	/* byte: level of the last frame built */
#define TRACE_TXDONE 0x32D04u	/* stock string "muTxDone" */

typedef void (*stock_void_t)(void);

/* the request bit of a port */
static inline uint32_t port_bit(uint32_t port)
{
	return port ? 0x2000 : 0x1000;
}

/* stock 0x32994: the MU port u is done.  First the units of its transmission that are still on a hardware queue are finished (the first one waits at
 * most 4 ticks for a watched interrupt bit, which it acknowledges), and QUEUE_CURRENT is dropped when it is one of them.  When it was the sounding
 * that ended: a mode other than 1 or 2 just counts it as dropped; with mode 1 or 2 the request bit of the port is raised and awaited, the narrowest
 * width and the guard interval of the stations are found, the units are built, and the port stays taken if one went.
 * Otherwise the port is free: the hardware queue goes on with its next unit, and so do those that waited for the port.
 * Returns nothing (every caller discards r0). */
void os_unit_finish(uint32_t u, uint32_t mode)
{
	uint32_t mu = R32(u + MUP_SENDS), q, c, tick = 0, irq, i, e, f, n, wake, bit, m, b;

	if (mu == 0)
		return;
	for (i = 3; i-- > 0;) {
		e = R32(mu + MUX_QUEUES + 4 * i);
		if (e == 0 || R32(e + TXQ_HWQ) == 0)
			continue;
		if (R8(e + TXQ_AIR_LEFT) != 0) {
			os_trace(TRACE_TXDONE, e);
			STOCK(AT_GIVE_UP, stock_void_t)();
		}
		if (tick == 0) {
			tick = R32(SYS_TIMER);
			while ((irq = R32(REG_IRQ_CAUSE_A) & IRQ_WATCH) == 0) {
				if (R32(SYS_TIMER) - tick >= 4)
					break;
			}
			if (irq != 0) {
				R32(REG_IRQ_CAUSE_A) = ~irq;
				if (irq & IRQ_BIT13) {
					uint32_t lo = R32(COUNT_BIT13_ACKED), hi = R32(COUNT_BIT13_ACKED + 4);

					R32(COUNT_BIT13_ACKED) = lo + 1;
					R32(COUNT_BIT13_ACKED + 4) = hi + (lo + 1 < lo);
				}
				os_rx_poll();
			}
		}
		if (R32(e + TXQ_HWQ) != 0)
			os_ring_reap(e);
	}
	f = R32(QUEUE_CURRENT);
	if (f != 0 && R32(f + TXQ_MU_UNIT) == mu) {
		R32(REG_IRQ_MASK_A) = IRQ_RESET_VAL;
		R32(QUEUE_CURRENT) = 0;
	}
	f = R8(u + MUP_MEMBERS);
	if (f & 0x80) {
		if (mode != 1 && mode != 2) {
			R8(u + MUP_MEMBERS) = 0;
			R32(STAT_DROPPED) = R32(STAT_DROPPED) + 1;
		} else {
			R8(u + MUP_MEMBERS) = f & ~0x80;
			if ((R16(QUEUES_ENABLED) & R16(R32(mu + MUX_HWQ) + HWQ_BIT)) != 0) {
				bit = port_bit(R8(u + MUP_NUMBER));
				R32(REG_REQUEST) = R32(REG_REQUEST) | bit;
				while ((R32(REG_REQUEST_ACK) & bit) == 0)
					;
				R8(mu + MUX_WIDTH) = 3;
				R8(mu + MUX_SHORT_GI) = 1;
				for (i = 3; i-- > 0;) {
					if (!(R8(u + MUP_MEMBERS) & (1u << i)))
						continue;
					b = R8(R32(R32(R32(mu + MUX_GROUP) + MUG_STATIONS + 4 * i) + STN_MU_RATE));
					if (((b >> 4) & 3) < R8(mu + MUX_WIDTH))
						R8(mu + MUX_WIDTH) = (b >> 4) & 3;
					b = R8(R32(R32(R32(mu + MUX_GROUP) + MUG_STATIONS + 4 * i) + STN_MU_RATE));
					if (((b >> 6) & 1) < R8(mu + MUX_SHORT_GI))
						R8(mu + MUX_SHORT_GI) = (b >> 6) & 1;
				}
				n = 0;
				for (i = 3; i-- > 0;) {
					if (!(R8(u + MUP_MEMBERS) & (1u << i)))
						continue;
					e = R32(mu + MUX_QUEUES + 4 * i);
					if (e == 0 || R32(e + TXQ_HWQ) != 0 || R8(e + TXQ_REAP) >= 2 || R8(e + TXQ_CONTROL) != 0 ||
					    R8(R32(e + TXQ_STA) + STN_SLEEP) != 0)
						continue;
					os_tx_build(R32(u + MUP_HWQS) + (i << 6), e, mu, 0, DP_STATE);
					R8(LAST_LEVEL) = R8(mu + MUX_WIDTH);
					R8(e + TXQ_AIR_BIT) = 0x80;
					if (R32(e + TXQ_HWQ) != 0)
						n++;
				}
				os_req(R8(u + MUP_NUMBER));
				R32(REG_REQUEST) = R32(REG_REQUEST) & ~port_bit(R8(u + MUP_NUMBER));
				if (n != 0)
					return;
			}
		}
	}
	R32(u + MUP_SENDS) = 0;
	c = R32(mu + MUX_HWQ);
	b = R8(c + HWQ_STARTED);
	R8(c + HWQ_STARTED) = b + 1;
	m = 1u << (b & 3);
	R8(c + HWQ_TO_START) = R8(c + HWQ_TO_START) - m;
	R8(c + HWQ_DONE) = R8(c + HWQ_DONE) | m;
	R16(QUEUES_FINISHED) = R16(QUEUES_FINISHED) | R16(c + HWQ_BIT);
	wake = R16(c + HWQ_WAKE);
	R16(c + HWQ_WAKE) = 0;
	while (wake != 0) {
		q = QUEUE_BLOCKS + ((31 - __builtin_clz(wake)) << 6);
		os_req_start(q);
		wake -= R16(q + HWQ_BIT);
	}
}

/* ------------------------------------------------------------------ 0x349A8 */
#define LIM_ALL 0xFFFu		/* the bits 4..15 of PEER_VHT_RATES when no more than two streams are received */

uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_queue_limit_call(const uint8_t *p, uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f);
uint32_t os_rate_session_on(uint32_t n, uint32_t b);
uint32_t os_rate_session_off(uint32_t n, uint32_t b);
uint32_t os_slot_flag(const uint8_t *p, uint32_t n, uint32_t v);
uint32_t os_blk_call(const uint8_t *p, uint32_t a, uint32_t b);

/* what the host said of the station o (PEER) */
static inline uint32_t sta_rec(uint32_t o)
{
	return STA(R16(o + STN_NUMBER)) + ASSOC_PEER;
}

/* the width at which a station of PEER_WIDTH g is sent to, as CUR_WIDTH */
static uint32_t link_cap(uint32_t g)
{
	uint32_t n;

	if (g == 0)
		return 0;
	if (g == 1)
		return R32(CUR_WIDTH) != 0;
	n = R32(CUR_WIDTH);
	if (g == 2)
		return n < 4 ? n & 0xFF : 4;
	if (g == 3)
		return n < 5 ? n & 0xFF : 5;
	return 4;
}

/* the station receives one or two streams only */
static int rate_all(uint32_t rec)
{
	uint32_t v = R8(rec + PEER_VHT_RATES) | R8(rec + PEER_VHT_RATES_1) << 8 | R8(rec + PEER_VHT_RATES_2) << 16 | (uint32_t)R8(rec + PEER_VHT_RATES_3) << 24;

	return ((v >> 4) & 0xFFF) == LIM_ALL;
}

/* length limit that the record rec allows to a frame of class `cls` (0 .. 3).  The stock leaves its earlier 1 in the register for a record of class 3. */
static uint32_t frame_limit(uint32_t rec, uint32_t cls)
{
	uint32_t c, lim, cap;

	if (R32(rec + PEER_VHT_CAPS) == 0) {
		lim = (R8(rec + PEER_HT_CAPS_1) & 8) ? 0xEFE : 0x1EFF;
		cap = cls < 2 ? 0xEFE : 0x1EFF;
	} else {
		c = R8(rec + PEER_VHT_CAPS) & 3;
		if (c == 0)
			lim = 0xF37;
		else if (c == 3)
			lim = 1;
		else {
			lim = c == 1 ? 0x1F37 : 0x2CBE;
			if (link_cap(R8(rec + PEER_WIDTH)) <= 4 && rate_all(rec))
				lim = R32(FULL_RATE_LIMIT);
		}
		cap = cls == 2 ? 0x1F37 : cls == 3 ? 0x2CBE : 0xF37;
	}
	return lim < cap ? lim : cap;
}

/* stock 0x349A8: handle a management frame p whose kind (word at p + 8) is 0 or 2.  The body is copied to the stack (0x2B bytes for kind 0,
 * 0xF for kind 2) and its first byte is the header: bits 2..4 = type (0 = data, 1 = control), bits 0..1 = class.
 * Kind 0, type 0: look up the object by the 6 bytes at +0x10, work out the length limit of its station and hand the frame to 0x294C0, then set the
 * object's bit.  Kind 2, type 0: look up the object by the bytes at +9, set its slot flag from the same limit rule and clear its bit.
 * Type 1 (either kind): look the object up and call 0x28EA0 with the frame byte.  Returns 0 when the first lookup fails, else 1. */
uint32_t os_block_ack_cmd(const uint8_t *p)
{
	uint32_t w[12];
	uint8_t *b = (uint8_t *)w;
	uint32_t kind = p[8] | p[9] << 8 | p[10] << 16 | (uint32_t)p[11] << 24, o, rec, lim;

	if (kind == 0) {
		os_memmove_lib(b, p + 0xC, 0x2B);
		if (b[0] & 0x1C) {
			if (((b[0] >> 2) & 7) != 1)
				return 1;
			o = os_hash_find_exact(1, (const uint16_t *)(b + 0x10));
			if (o != 0)
				os_blk_call((const uint8_t *)o, b[0x17], 1);
			return 1;
		}
		o = os_hash_find_exact(1, (const uint16_t *)(b + 0x10));
		if (o == 0)
			return 0;
		lim = frame_limit(sta_rec(o), b[0] & 3);
		os_queue_limit_call((const uint8_t *)o, b[0x19], w[3], b[0x17], b[0] & 3, b[0x24] << 24 | w[8] >> 8, lim);
		os_rate_session_on(R16(o + STN_NUMBER), b[0x18]);
		return 1;
	}
	if (kind == 2) {
		os_memmove_lib(b, p + 0xC, 0xF);
		if (b[0] & 0x1C) {
			if (((b[0] >> 2) & 7) != 1)
				return 1;
			o = os_hash_find_exact(1, (const uint16_t *)(b + 9));
			if (o != 0)
				os_blk_call((const uint8_t *)o, b[8], 0);
			return 1;
		}
		o = os_hash_find_exact(1, (const uint16_t *)(b + 9));
		if (o == 0)
			return 1;
		rec = sta_rec(o);
		if (R32(rec + PEER_VHT_CAPS) == 0)
			lim = (R8(rec + PEER_HT_CAPS_1) & 8) ? 0xEFE : 0x1EFF;
		else
			lim = (R8(rec + PEER_VHT_CAPS) & 3) == 0 ? 0xF37 : (R8(rec + PEER_VHT_CAPS) & 3) == 1 ? 0x1F37 : (R8(rec + PEER_VHT_CAPS) & 3) == 2 ? 0x2CBE : 1;
		os_slot_flag((const uint8_t *)o, b[8], lim);
		os_rate_session_off(R16(o + STN_NUMBER), w[1]);
	}
	return 1;
}

/* ------------------------------------------------------------------ 0x282EC */
uint32_t os_radio_pause(void);
uint32_t os_event_set_20(void);
uint32_t os_delay(uint32_t n);
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
uint32_t os_acnt_note(uint32_t a, uint32_t b);

#define SYS_B (MAC_REGS + 0x1000)	/* second register page */
#define GS_STATE_MSG 0x2880Cu	/* stock string "TxReset:State" */
#define GS_BUSY_MSG 0x2881Cu	/* stock string "TxReset:Busy" */
#define NQ 14			/* hardware queues */

static inline void rmw32(uint32_t a, uint32_t clr, uint32_t set)
{
	R32(a) = (R32(a) & ~clr) | set;
}

/* wait until the tick counter has moved on by n */
static void wait_ticks(uint32_t n)
{
	uint32_t t = R32(SYS_TIMER);

	while (R32(SYS_TIMER) - t < n)
		;
}

/* log the queue u (stock trace + halt service, which comes back when stubbed) */
static void trace_unit(uint32_t msg, uint32_t u)
{
	os_trace(msg, u);
	STOCK(AT_GIVE_UP, stock_void_t)();
}

/* take the slot k of the descriptor r back: it can be sent again.  Returns nothing. */
static void release_packet(uint32_t r, uint32_t k, uint32_t unit)
{
	uint32_t x;

	R32(r + MACD_SLOT) = 0;
	R8(k + SLOT_POST) = 2;
	R16(unit + TXQ_AIR_FLAGS) = R16(unit + TXQ_AIR_FLAGS) | 0x80;
	if (R8(r + MACD_RESULT + 1) != 0) {
		if (R8(k + SLOT_STATE) < 2) {
			R8(k + SLOT_STATE) = 2;
			x = R32(R32(k + SLOT_BUFFER) + TXB_FRAME);
			R16(x + HDR_CONTROL) = R16(x + HDR_CONTROL) | RETRY_BIT;
		}
		R16(unit + TXQ_AIR_FLAGS) = R16(unit + TXQ_AIR_FLAGS) | 0x10;
	}
	R8(unit + TXQ_AIR_LEFT) = R8(unit + TXQ_AIR_LEFT) - 1;
	R32(r + MACD_RESULT) = 1;
	if (R32(unit + TXQ_PKT) == k) {
		R32(unit + TXQ_PKT) = 0;
		R32(k + SLOT_NEXT) = R32(PKT_FREE);
		R32(PKT_FREE) = k;
	}
}

/* stock 0x282EC: reset the transmit path (no argument, returns nothing: the callers drop r0).  With the IRQs masked and the timer registers saved, the
 * radio is put in its reset state and every hardware queue is drained: the slots given to the MAC (as many as the units on the air and behind it
 * count) are taken back and the units end (stock 0x32624); then the two MU ports are finished (0x32994), the registers
 * come back and the event 0x12DC is raised. */
void os_tx_reset(void)
{
	uint32_t cpsr, t, k, i, n, fp = 0, blk, r, pkt, unit;
	uint32_t sav_f80, sav_2d4, sav_e00, bank, hw3e;

	os_radio_pause();
	{
		uint32_t m;

		__asm__ volatile("mrs %0, apsr\n\torr %1, %0, #0xC0\n\tmsr cpsr_c, %1" : "=&r"(cpsr), "=&r"(m) : : "memory");
	}
	hw3e = R16(QUEUES_FINISHED + 2);
	R16(QUEUES_FINISHED + 2) = 0;
	sav_f80 = R32(REG_RADAR_CTRL);
	bank = os_bank_read(0x83);
	sav_2d4 = R32(REG_CTRL);
	sav_e00 = R32(MAC_REGS + 0xE00);
	rmw32(REG_RADIO_CTRL_2, 2, 0);
	rmw32(REG_RADIO_CTRL, 0, 0x80);
	os_bank_write(0x83, 0x1B);
	os_delay(0x3E8);
	rmw32(REG_RADAR_CTRL, 1, 0);
	R32(REG_RADAR_READ) = 0;
	rmw32(MAC_REGS + 0xE00, 1, 0);
	rmw32(REG_CTRL, 0, 0x30);
	rmw32(MAC_REGS + 0x8E4, 0, 2);
	rmw32(SYS_B + 0x3C, 0, 0x10000);
	R32(REG_REQUEST) = 0x800003FF;
	t = R32(SYS_TIMER);
	n = R32(REG_BUSY);	/* read once: the stock does not look at it again while it waits */
	while ((n & 0x20000000) && R32(DMA_REGS + 0x90) && R32(DMA_REGS + 0x94) && R32(DMA_REGS + 0x98)) {
		if (R32(SYS_TIMER) - t >= 0x4E20)
			break;
	}
	t = R32(SYS_TIMER);
	while (R32(REG_REQUEST_ACK) != 0x3FF) {
		if (R32(SYS_TIMER) - t >= 0x190)
			break;
	}
	wait_ticks(10);
	os_txq_events(0);
	R32(QUEUE_CURRENT) = 0;
	for (k = 0; k < NQ; k++) {
		blk = QUEUE_BLOCKS + HWQ_SIZE * k;
		unit = R32(blk + HWQ_ON_AIR);
		if (unit != 0) {
			n = R8(unit + TXQ_AIR_LEFT);
			if (R32(blk + HWQ_BEHIND) != 0)
				n += R8(R32(blk + HWQ_BEHIND) + TXQ_AIR_LEFT);
			r = R32(blk + HWQ_DESC) + MACD_SIZE * ((R8(blk + HWQ_INDEX) - n) & R8(blk + HWQ_MASK));
			if (n != 0) {
				for (i = 0; i < 0x80; i++) {
					pkt = R32(r + MACD_SLOT);
					if (pkt != 0) {
						unit = R32(pkt + SLOT_TXQ);
						if (R8(unit + TXQ_AIR_LEFT) == 0 || R8(pkt + SLOT_POST) != 5)
							trace_unit(GS_STATE_MSG, unit);
						release_packet(r, pkt, unit);
						if (--n == 0)
							break;
					}
					r = R32(r + MACD_NEXT);
				}
			}
			for (unit = R32(blk + HWQ_ON_AIR); unit != 0; unit = R32(blk + HWQ_ON_AIR)) {
				if (R8(unit + TXQ_AIR_LEFT) != 0)
					trace_unit(GS_BUSY_MSG, unit);
				os_ring_reap(unit);
				fp = (fp + 1) & 0xFF;
			}
		}
		R32(R32(blk + HWQ_DOORBELL)) = 0;
		R32(R32(blk + HWQ_DOORBELL) + 4) = 0;
		R8(blk + HWQ_INDEX) = 0;
	}
	os_unit_finish(SPARE_UNIT_0, 0xFFFFFFFF);
	os_unit_finish(SPARE_UNIT_1, 0xFFFFFFFF);
	os_acnt_note(7, fp);
	R32(REG_EV_RING_WRITE) = R32(EV_RING_START);
	R32(EV_RING_READ) = R32(EV_RING_START);
	t = R32(MAC_REGS + 0x804);
	R32(REG_RESTART) = 2;
	R32(MAC_REGS + 0x804) = t & ~0x8000000u;
	t = R32(SYS_TIMER);
	while (R32(SYS_TIMER) == t)
		;
	for (i = 0x80; i <= 0x88; i += 4)
		rmw32(DMA_REGS + i, 0x80000000, 0);
	for (i = 0x80; i <= 0x88; i += 4)
		rmw32(DMA_REGS + i, 0, 0x80000000);
	wait_ticks(10);
	R32(REG_REQUEST) = 0x80000000;
	rmw32(SYS_B + 0x3C, 0x10000, 0);
	rmw32(REG_RADIO_CTRL_2, 0, 2);
	R32(REG_RADAR_CTRL) = sav_f80;
	os_bank_write(0x83, bank);
	R32(REG_RADAR_CTRL) = sav_f80;
	R32(MAC_REGS + 0xE00) = sav_e00;
	R32(REG_CTRL) = sav_2d4;
	rmw32(MAC_REGS + 0x8E4, 2, 0);
	rmw32(REG_RADIO_CTRL, 0x80, 0);
	R32(REG_IRQ_MASK_A) = IRQ_RESET_VAL;
	R32(REG_IRQ_CAUSE_A) = 0xFFF7FFFF;
	rmw32(EVENTS_LEFT_A, 0x80000, 0);
	R16(QUEUES_SWITCHED) = R16(QUEUES_SWITCHED) | hw3e;
	R16(QUEUES_FINISHED + 2) = hw3e;
	__asm__ volatile("msr cpsr_c, %0" : : "r"(cpsr) : "memory", "cc");
	os_event_set_20();
	R32(STAT_TX_RESTARTS) = R32(STAT_TX_RESTARTS) + 1;
}
