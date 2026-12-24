/* irq.c - interrupts, events and their history */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "open_calls.h"

/* ---- the dispatcher of the second interrupt 0x2B24 and 0x3C0F4, the next beacon time put back on a multiple of the beacon period */

typedef void (*fn_t)(void);

uint32_t os_cpu_id(void);
uint32_t os_timer0_ack(void);
void os_tick(void);
uint32_t os_dma_irq(void);
void os_sys_irq(void);
void os_mac_soft(void);

#define IRQ_SERVED	0x004001A2u	/* the bits 1, 5, 7, 8 and 22 only: the others tested below never come */
#define IRQ_TABLE	0x44398u	/* handlers, indexed by the number of leading zeros; 32 (nothing pending) = empty */

static inline void count(uint32_t bit)
{
	uint32_t p = IRQ_COUNTS + 8 * bit + 4 * os_cpu_id();

	R32(p) = R32(p) + 1;
}

/* stock 0x2B24 (): the pending interrupts of the controller.  The bits 5 and 7 (4: never) are counted and served first; if one bit at most remains, it is counted and its
 * handler taken in the table, otherwise the remaining ones are served in a fixed order, not counted.  The clock is noted at the start and at the end. */
void os_irq_dispatch(void)
{
	uint32_t w = R32(REG_INTR_PENDING) & IRQ_SERVED, p, z;

	p = COUNT_IRQS + 4 * os_cpu_id();
	R32(p) = R32(p) + 1;
	R32(IRQ_START) = R32(CLOCK_US);
	R32(IRQ_PENDING_2) = w;
	R32(IRQ_PENDING) = w;
	if (w & 0x10) {
		count(4);
		os_timer0_ack();
		w ^= 0x10;
	}
	if (w & 0x20) {
		count(5);
		os_tick();
		w ^= 0x20;
	}
	if (w & 0x80) {
		count(7);
		os_dma_irq();
		w ^= 0x80;
	}
	if ((w & (w - 1)) != 0) {
		if (w & 0x100)
			os_sys_irq();
		if (w & 2)
			os_mac_soft();
	} else {
		z = w != 0 ? (uint32_t)__builtin_clz(w) : 32;
		if (z < 32)
			count(31 - z);
		((fn_t)(uintptr_t)R32(IRQ_TABLE + 4 * z))();
	}
	R32(IRQ_END) = R32(CLOCK_US);
}

/* stock 0x3C0F4 (): when the request word BCN_REALIGN is set, a station of the map +0x380 exists and the slot register +0x2E8 is 0, the next beacon time (+0x608, 64 bits)
 * becomes the first multiple of the period (slots +0x2E0 + 1) * (+0x618) * 1024 after the clock (+0x600), the timer is loaded (+0x640 = 2) and the request cleared. */
void os_tsf_align(void)
{
	uint32_t map = R32(REG_BSS_MAP), slots, lo, hi, period;
	uint64_t now, t, late;

	if (R32(BCN_REALIGN) == 0 || map == 0 || R32(REG_BSS_CURRENT) != 0)
		return;
	slots = R32(REG_BSS_SLOTS);
	lo = R32(CLOCK_US);
	hi = R32(REG_CLOCK_HIGH);
	now = (uint64_t)hi << 32 | lo;
	period = (R32(REG_BEACON_INTERVAL) * (slots + 1)) << 10;
	os_sdiv64_body(now, period, &late);
	t = now + period - late;
	R32(REG_BEACON_NEXT) = (uint32_t)t;
	R32(REG_BEACON_NEXT_HIGH) = (uint32_t)(t >> 32);
	R32(REG_TIMER_LOAD) = 2;
	R32(BCN_REALIGN) = 0;
}

/* stock 0x21D8: the byte TASK_STATE cleared; returns 0 */
uint32_t os_flag_clear(void)
{
	R8(TASK_STATE) = 0;
	return 0;
}

/* ------------------------------------------------------------------ 0x3FD4 */
/* stock 0x3FD4: latency histogram of the busy bits 0x700000 of the register REG_BF_CTRL (only when the byte RETUNE_ON is set and the byte RETUNE_STOPPED is not 1).
 * The timer CLOCK_US goes to STOP_START, the IRQ mask is raised (the stock service 0xD4(0x80) returns the old one), the timer goes to STOP_MASKED, the
 * register is written 5 and read; while a busy bit stays set it is polled again, the timer being sampled every 21st poll (the elapsed ticks r7 since the first
 * sample), and over 0x3E80 ticks the word TRACE_ON is set to 1 and the wait ends.  The elapsed ticks pick one of eight counters of the table RETUNE_WAITS (under
 * 0x3E8, 0x7D0, 0xFA0, 0x1770, 0x1F40, 0x2EE0, up to 0x3E80, above), which is incremented; the byte RETUNE_STOPPED becomes 1, the IRQ mask comes back and the timer goes
 * to STOP_END.  Returns 0 (first byte clear), 1 (second byte set) or STOP_END. */
uint32_t os_radio_pause(void)
{
	uint32_t m, t0, d = 0, c = 1, t, k;

	if (R8(RETUNE_ON) == 0)
		return 0;
	if (R8(RETUNE_STATE) == 1)
		return 1;
	R32(STOP_START) = R32(CLOCK_US);
	m = os_cpsr_mask_d4(0x80);
	R32(STOP_MASKED) = R32(CLOCK_US);
	R32(REG_BF_CTRL) = 5;
	t0 = R32(CLOCK_US);
	if ((R32(REG_BF_CTRL) & 0x700000) != 0) {
		while ((R32(REG_BF_CTRL) & 0x700000) != 0) {
			t = c;
			c++;
			if (t > 0x14) {
				c = 0;
				d = R32(CLOCK_US) - t0;
			}
			if (d > 0x3E80) {
				R32(TRACE_ON) = 1;
				break;
			}
		}
	}
	if (d < 0x3E8)
		k = 0;
	else if (d < 0x7D0)
		k = 1;
	else if (d < 0xFA0)
		k = 2;
	else if (d < 0x1770)
		k = 3;
	else if (d < 0x1F40)
		k = 4;
	else if (d < 0x2EE0)
		k = 5;
	else if (d <= 0x3E80)
		k = 6;
	else
		k = 7;
	R32(RETUNE_WAITS + 4 * k) = R32(RETUNE_WAITS + 4 * k) + 1;
	R8(RETUNE_STATE) = 1;
	os_cpsr_mask_d4(m);
	R32(STOP_END) = R32(CLOCK_US);
	return STOP_END;
}

/* ------------------------------------------------------------------ 0x4530 */
/* stock 0x4530: a request of the mailbox about a block that this firmware never has: its byte + 4 says none. Returns 0. */
uint32_t os_blk_note(uint8_t *p)
{
	p[4] = 0;
	return 0;
}

/* ---- the interrupt handler of the MAC events 0x217C4 and the part of its work that it leaves to a software interrupt, 0x219D8 */

void os_txq_events(uint32_t ev);
void os_txq_kick(void);
void os_rx_poll(void);
uint32_t os_ctl(uint32_t x);
void os_unit_finish(uint32_t u, uint32_t mode);
void os_tsf_align(void);
uint32_t os_beacon_next(uint32_t n);
uint32_t os_bss_step(uint32_t n);
uint32_t os_tx_restart_irq_a(void);
uint32_t os_tx_restart_irq_b(void);
uint32_t os_radar_poll(void);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
void os_host_irq_radar(void);
uint32_t os_evt_cause(uint32_t ev);


#define A_ALL		0x9C08A882u
#define A_RX		0x84002880u
#define A_LATER		0x18080002u
#define C_ALL		0x0019F0C0u
#define C_UNITS		0x0019E000u

static void causes_a(uint32_t a, uint32_t b)
{
	uint32_t lo, hi;

	R32(REG_IRQ_CAUSE_A) = ~a;
	if (a & 0x8000)
		os_txq_events(b);
	if (a & A_RX) {
		if (a & 0x2000) {
			lo = R32(COUNT_BIT13_ACKED);
			hi = R32(COUNT_BIT13_ACKED + 4);
			R32(COUNT_BIT13_ACKED) = lo + 1;
			R32(COUNT_BIT13_ACKED + 4) = hi + (lo == 0xFFFFFFFF);
			R32(REG_HOST_IRQ) = 0x40000;
		}
		os_rx_poll();
	}
	R32(TX_ON_AIR) = 0;
	if (a & A_LATER) {
		R32(EVENTS_LEFT_A) |= a;
		R32(REG_INTR_SOFT) = 2;
	}
}

static void causes_b(uint32_t a, uint32_t b)
{
	if (b & 4) {
		R32(REG_TX_DONE) = ~1u;
		if (!(a & 0x8000))
			R32(REG_IRQ_MASK_A) = A_ALL;
	}
	if (b & 0x18) {
		R32(EVENTS_LEFT_B) |= b;
		R32(REG_INTR_SOFT) = 2;
	}
	for (;;) {
		R32(REG_IRQ_CAUSE_B) = ~b;
		if (!(b & 4) || !(R8(REG_TX_DONE) & 1))
			break;
		R32(REG_TX_DONE) = ~1u;
	}
}

static void causes_c(uint32_t c)
{
	R32(REG_IRQ_CAUSE_C) = ~c;
	if (c & 0x1000)
		os_txq_kick();
	if (c & C_UNITS) {
		if (c & 0x80000) {
			os_ctl(0);
			os_unit_finish(SPARE_UNIT_0, 0);
		}
		if (c & 0x100000) {
			os_ctl(1);
			os_unit_finish(SPARE_UNIT_1, 0);
		}
		if (c & 0x6000)
			os_unit_finish(SPARE_UNIT_0, (c & 0x4000) ? 1 : 2);
		if (c & 0x18000)
			os_unit_finish(SPARE_UNIT_1, (c & 0x10000) ? 1 : 2);
	}
	if (c & 0xC0) {
		R32(EVENTS_LEFT_C) |= c;
		R32(REG_INTR_SOFT) = 2;
	}
}

void os_mac_irq_body(void) __attribute__((used, noinline));
void os_mac_irq_body(void)
{
	uint32_t id = os_cpu_id(), a, b, c, n;

	c = R32(REG_IRQ_CAUSE_C);
	b = R32(REG_IRQ_CAUSE_B);
	(void)R32(REG_INTR_ACK + 0x200 * id);		/* acknowledges the interrupt of this core */
	a = R32(REG_IRQ_CAUSE_A);
	n = COUNT_MAC_IRQS + 4 * os_cpu_id();
	R32(n) = R32(n) + 1;
	if (a & A_ALL)
		causes_a(a, b);
	if (b & 0x1C)
		causes_b(a, b);
	if (c & C_ALL)
		causes_c(c);
}

/* stock 0x217C4, an interrupt handler (entered by the vector 0x18, returns by `subs pc, lr, #4`, all the registers kept): the three cause registers of the MAC
 * are read, each one cleared and served.  The urgent causes (transmit queues, receive, control units) are served here; the others are added to the
 * words EV_A / EV_B / EV_C and the software interrupt 1 raised, whose handler is 0x219D8. */
__attribute__((naked)) void os_mac_irq(void)
{
	__asm__ volatile("push	{r0-r12, lr}\n\tbl	os_mac_irq_body\n\tpop	{r0-r12, lr}\n\tsubs	pc, lr, #4");
}

/* stock 0x219D8 (): the causes left by 0x217C4, taken with the interrupts masked.  A bit 28: beacon time (the clock noted, 0x3C0F4; the flag 1 of the
 * object of the current slot is cleared if the slot has no word +0x1C); A bit 27: next slot; A bit 1, or else bit 19: ticks; B bits 3-4: the tick table runs,
 * then 80 bytes are copied and acknowledged; C bits 6-7: 0xD4808350. */
void os_mac_soft(void)
{
	uint32_t s, a, b, c, n;

	R32(REG_INTR_SOFT) = 0;
	s = cpsr_read();
	cpsr_write_c(s | 0xC0);
	c = R32(EVENTS_LEFT_C);
	b = R32(EVENTS_LEFT_B);
	a = R32(EVENTS_LEFT_A);
	R32(EVENTS_LEFT_A) = 0;
	R32(EVENTS_LEFT_B) = 0;
	R32(EVENTS_LEFT_C) = 0;
	cpsr_write_c(s);
	if (a & IRQ_A_BEACON_TIME) {
		R32(SWITCH_BEACON_SEEN) = 1;
		R32(SWITCH_BEACON_US) = R32(CLOCK_US);
		os_tsf_align();
	}
	if (a & IRQ_A_BEACON_SENT) {
		n = (R32(REG_BSS_CURRENT) >> 8) & 0x3F;
		os_beacon_next(n);
		os_bss_step(n);
	}
	if (a & 2)
		os_tx_restart_irq_a();
	else if (a & 0x80000)
		os_tx_restart_irq_b();
	if ((b & 0x18) && os_radar_poll() != 0) {
		os_memmove_lib((uint8_t *)RADAR_HOST, (const uint8_t *)RADAR_FOUND, 0x50);
		os_host_irq_radar();
	}
	if (c & 0xC0)
		os_evt_cause(c);
}

/* ---- the IRQ-mask service 0xD4 and the ROM release 0x23A0 */

/* stock 0xD4 (m; r1-r3 scratch, r12 untouched): the CPSR control bits (the 6 low ones) are ORed with m and written back (msr cpsr_c), so the IRQ / FIQ
 * mask goes up by the bits of m; returns the old CPSR with those 6 bits cleared (the value a caller hands back to the same service, as the new m,
 * to restore the mask). */
uint32_t os_cpsr_mask_d4(uint32_t m)
{
	uint32_t c;

	__asm__ volatile("mrs %0, apsr" : "=r"(c) : : "memory");
	__asm__ volatile("msr cpsr_c, %0" : : "r"((c & 0x3F) | m) : "memory", "cc");
	return c & ~0x3Fu;
}

/* ---- the interrupt of the system block 0x1134 and the periodic interrupt 0x2CEC */

typedef void (*fn_t)(void);

void os_stats_tick(void);
uint32_t os_flag_raise(void);


/* adds the cause bit to the pending word of the task, whose semaphore is posted (ROM ROM_SEMAPHORE_PUT) if none was pending; IRQ masked */
static inline void cause_post(uint32_t s, uint32_t bit)
{
	uint32_t old;

	cpsr_write_c(s | 0x80);
	old = R32(TASK_PENDING);
	R32(TASK_PENDING) = old | bit;
	if (old == 0)
		ROM_TX(ROM_SEMAPHORE_PUT, uint32_t (*)(uint32_t))(CMD_SEMAPHORE);
	cpsr_write_c(s);
}

/* stock 0x1134 (): interrupt of the system block.  The last two times are noted, the enabled causes collected and cleared until none is left (10 turns at most); bit 1: cause
 * 0x400 to the task; bit 3: an empty function; bit 0: time noted, cause 1 to the task. */
void os_sys_irq(void)
{
	uint32_t prev = R32(HOST_IRQ_AT), mask = R32(REG_HOST_MASK), got = 0, w, s, n;

	R32(HOST_IRQ_BEFORE) = prev;
	R32(HOST_IRQ_AT) = R32(CLOCK_US);
	for (n = 0; n < 10; n++) {
		w = R32(REG_HOST_CAUSE) & mask;
		if (w == 0)
			break;
		got |= w;
		R32(REG_HOST_CAUSE) = ~w;
	}
	if (got & 2) {
		w = R32(COUNT_HOST_IRQ_1) + 1;
		s = cpsr_read();
		R32(COUNT_HOST_IRQ_1) = w;
		cause_post(s, 0x400);
	}
	if (got & 1) {
		R32(HOST_CMD_AT) = R32(CLOCK_US);
		R32(COUNT_HOST_IRQ_0) = R32(COUNT_HOST_IRQ_0) + 1;
		s = cpsr_read();
		R32(TASK_FLAGS) = 1;
		cause_post(s, 1);
	}
}

/* stock 0x2CEC (): periodic interrupt: acknowledged (bit 2 of REG_PINS_OUT toggled), counted (COUNT_PERIODIC, and per core), statistics; the task flag raised
 * unless the byte CFG_CHANNEL_DONE
 * is set; then the stock calls two empty functions (0x20FA8, 0x20F58, `bx lr`): left out. */
void os_periodic_irq(void)
{
	uint32_t p;

	R16(REG_PINS_OUT) ^= 4;
	R32(COUNT_PERIODIC) = R32(COUNT_PERIODIC) + 1;
	p = COUNT_PERIODIC_CORE + 4 * os_cpu_id();
	R32(p) = R32(p) + 1;
	os_stats_tick();
	if (R8(CFG_CHANNEL_DONE) == 0)
		os_flag_raise();
}

/* ---- 0x7984 (a register table written twice through the serial window BUS_DATA / BUS_ADDR, once per state of bit 7 of 0x80002048) and two D48
 * event signals, 0xD4808350 and 0xD4809310 (a counter, then the ThreadX event flags set, ROM ROM_EVENT_SET) */

uint32_t os_clk_mode(uint32_t a);

#define TX_FLAGS_SET(g, f) ROM_TX(ROM_EVENT_SET, uint32_t (*)(uint32_t, uint32_t, uint32_t))((g), (f), 0)

/* stock 0x7984 (pushes r4..r6, lr; t = the table: halfword pairs (register, value), ended by (0xFF, 0xFF)): mode 5
 * (0x6F50), bit 7 of 0x80002048 cleared; then twice: each pair to BUS_ADDR / BUS_DATA, waiting for the busy bits 0x1C7 of
 * BUS_BUSY to clear after each, and bit 7 raised at the end of the pass.  Bit 7 cleared again, a last wait, then the ThreadX
 * object BUS_SEMAPHORE given back (ROM ROM_SEMAPHORE_PUT, the result). */
uint32_t os_reg_table_play(const volatile uint16_t *t)
{
	const uint32_t c = SYS_REGS + 0x48;
	const volatile uint16_t *p;
	uint32_t i, r, v;

	os_clk_mode(5);
	R32(c) = R32(c) & ~0x80u;
	for (i = 0; i < 2; i++) {
		p = t;
		for (;;) {
			r = p[0];
			v = p[1];
			p += 2;
			if (r == 0xFF && v == 0xFF)
				break;
			R32(BUS_ADDR) = r;
			R32(BUS_DATA) = v;
			while (R32(BUS_BUSY) & 0x1C7)
				;
		}
		R32(c) = R32(c) | 0x80;
	}
	R32(c) = R32(c) & ~0x80u;
	while (R32(BUS_BUSY) & 0x1C7)
		;
	return TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
}

/* stock 0xD4808350 (a = the causes of an interrupt): bit 6 = a sounding report came: os_mu_task is to read it. Returns a without this bit, else the result of
 * ThreadX. */
uint32_t os_evt_cause(uint32_t a)
{
	if (!(a & 0x40))
		return a;
	R32(MU_IRQS) += 1;
	return TX_FLAGS_SET(MU_EVENTS, 1);
}

/* stock 0xD4809310: the end of MU_TIMER: os_mu_task is to make the groups. Returns the result of ThreadX. */
uint32_t os_evt_post(void)
{
	R32(MU_TIMER_COUNT) += 1;
	return TX_FLAGS_SET(MU_EVENTS, 2);
}

/* ---- The asm statements clobber "memory" so the stores stay inside the masked region */

/* ------------------------------------------------------------------ 0x10FC family */
/* set the event bit in the word TASK_PENDING with the IRQs masked; the first event (the word was 0) gives the
 * semaphore CMD_SEMAPHORE (ROM_SEMAPHORE_PUT).  Returns the old word, or what the ROM returns for the first event. */
static inline uint32_t event_set(uint32_t bit)
{
	uint32_t o = irq_off(), old = R32(TASK_PENDING), r = old;

	R32(TASK_PENDING) = old | bit;
	if (old == 0)
		r = TX1(ROM_SEMAPHORE_PUT)(CMD_SEMAPHORE);
	irq_restore(o);
	return r;
}

/* stock 0x10FC: event bit 0x80 */
uint32_t os_event_set_80(void)
{
	return event_set(0x80);
}

/* stock 0x12A4: event bit 0x10 */
uint32_t os_event_set_10(void)
{
	return event_set(0x10);
}

/* stock 0x12DC: event bit 0x20 */
uint32_t os_event_set_20(void)
{
	return event_set(0x20);
}

/* stock 0x1314: event bit 0x40 */
uint32_t os_event_set_40(void)
{
	return event_set(0x40);
}

/* stock 0x72C: set (on != 0) or clear bit n of the interrupt-controller bitmap at
 * 0xF3001080 (read-modify-write of word n / 32).  Returns nothing (r0 left as is). */
void os_irq_bit(uint32_t n, uint32_t on)
{
	volatile uint32_t *reg = (volatile uint32_t *)0xF3001080 + (n >> 5);
	uint32_t bit = 1u << (n & 0x1f);
	uint32_t v = *reg;

	if (on)
		v |= bit;
	else
		v &= ~bit;
	*reg = v;
}
