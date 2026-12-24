/* ring.c - descriptor rings */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* stock 0x25458 (a = from, b = to, c = bytes, d = function called at the end, e = its argument, on the stack): a copy to the memory of the host, posted to
 * the third ring: the descriptor behind the last one is filled, cleaned from the cache and given to the engine. Returns PUSH_ROOM. */
uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	uint32_t p = R32(R32(PUSH_LAST) + COPY_NEXT), n;

	R32(p + COPY_CONTROL) = c | 0x20000;
	R32(p + COPY_CALL) = d;
	R32(p + COPY_USER) = e;
	R32(p + COPY_FROM) = a;
	R32(p + COPY_TO) = b;
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 1" : : "r"(p) : "memory");
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R32(REG_PUSH_LAST) = p;
	R32(PUSH_LAST) = p;
	n = R32(PUSH_ROOM) - 1;
	R32(PUSH_ROOM) = n;
	return n;
}

/* ------------------------------------------------------------------ 0x2B19C */
/* stock 0x2B19C: the receive ring starts again, its reader being held (bit 3 of MAC_REGS + 0x300) for that time.  bits and quota: as in os_rx_stamp_set, what the frames received
 * from now on carry in RXF_STAMP, and what the host asks of those that are for nobody (0, or the quota in force = no change).
 * Then, with the interrupts masked, all the free blocks of the memory of the frames, from RX_CURRENT to the one before the first frame not finished yet, are given to the
 * hardware from the first place of the ring on: a descriptor is 0x80004000, or 0x80030000 for the last block of the memory, then the address of the block.
 * Returns how many they are. */
uint32_t os_rx_ring_restart(uint32_t bits, uint32_t quota)
{
	uint32_t saved = R32(REG_RX_CTRL), old, stamp, desc, irq, n = 0, block, first, last, stop, bytes, lim = 0x200, eq;

	R32(REG_RX_CTRL) = saved & ~8u;
	if (quota != 0) {
		uint32_t cur = R32(QUOTA_NEXT);

		if (cur == 0)
			cur = QUOTA;
		if (os_memcmp_lib((const uint8_t *)(uintptr_t)cur, (const uint8_t *)(uintptr_t)quota, QUO_STAMP) == 0)
			quota = 0;
	}
	old = R32(RX_STAMP);
	stamp = (bits & 0x0FFFFFFFu) | (old & 0xF0000000u);
	if (old == stamp && quota == 0) {
		R32(RX_STAMP) = stamp;
	} else {
		stamp += 0x10000000u;
		R32(RX_STAMP) = stamp;
		if (quota != 0) {
			R32(quota + QUO_TIME) = R32(REG_CLOCK_FREE);
			R32(quota + QUO_STAMP) = stamp;
			R32(QUOTA_NEXT) = quota;
		}
	}
	os_acnt_note_word(6, stamp);
	irq = cpsr_read();
	cpsr_write_c(irq | 0xC0);
	R32(RX_NEXT) = R32(RX_CURRENT);
	R16(RX_REFILL) = 0;
	R16(RX_READ) = 0;
	block = R32(RX_SCAN);
	first = R32(RX_FREE_FRAME);
	last = R32(RX_BUF_END);
	while (first != block) {
		bytes = R16(block + RXF_BYTES);
		if (!(bytes & 0x8000))
			break;
		dc_inval(block);
		dc_inval(block + RXF_BYTES);
		block += RXF_SPAN(bytes);
		if (block > last)
			block = R32(RX_BUF_START);
	}
	eq = R32(RX_BUF_START) == block;
	R32(RX_SCAN) = block;
	desc = R32(RX_RING);
	stop = eq ? last : block - RXF_SIZE;
	block = R32(RX_NEXT);
	if (block != stop) {
		for (;;) {
			eq = block == last;
			R32(desc + 4) = block;
			n += 1;
			if (eq) {
				block = R32(RX_BUF_START);
				R32(desc) = 0x80030000u;
			} else {
				R32(desc) = 0x80004000u;
			}
			desc += 8;
			if (!eq)
				block += RXF_SIZE;
			if (n == lim) {
				if (n << 23)
					break;
				n = (n - 0x200) ^ 0x200;
				lim = R16(RX_READ) ^ 0x200;
				if (n == lim)
					break;
				desc -= 0x1000;
			}
			if (block == stop)
				break;
		}
	}
	R32(RX_NEXT) = block;
	R16(RX_REFILL) = n;
	R32(REG_RX_POSTED) = n << 3;
	cpsr_write_c(irq);
	R32(REG_RX_CTRL) = saved;
	return n;
}

/* ------------------------------------------------------------------ 0x6918 / 0x6998 */
/* the ring of TRACE_START: [0] first, [4] end, [8] head, [0xC] countdown; the logging flag is the word TRACE_ON, the
 * head is mirrored in TRACE_WRITE_COPY */
/* stock 0x6998: as os_ring_push2 for the single word a (no tick; the countdown stops at 1 and never clears the
 * flag). */
uint32_t os_ring_push1(uint32_t a)
{
	uint32_t c = R32(TRACE_LEFT), o, p, e;

	if (R32(TRACE_ON) == 0)
		return a;
	o = irq_off();
	if (c > 1)
		R32(TRACE_LEFT) = c - 1;
	p = R32(TRACE_WRITE);
	R32(p) = a;
	p += 4;
	e = R32(TRACE_END);
	if (e <= p)
		p = R32(TRACE_RING);
	R32(TRACE_WRITE_COPY) = p;
	R32(TRACE_WRITE) = p;
	irq_restore(o);
	return p;
}

/* stock 0x6918: when the logging flag is set, with the IRQs masked: count the countdown down (the flag is cleared when
 * it reaches 0), store the tick CLOCK_US and a at the head, advance it by two words (wrapping to the first slot at
 * the end).  Returns the new head, or a when the flag is clear. */
uint32_t os_ring_push2(uint32_t a)
{
	uint32_t c = R32(TRACE_LEFT), o, p, e;

	if (R32(TRACE_ON) == 0)
		return a;
	o = irq_off();
	if (c != 0) {
		c--;
		R32(TRACE_LEFT) = c;
		if (c == 0)
			R32(TRACE_ON) = 0;
	}
	p = R32(TRACE_WRITE);
	R32(p) = R32(CLOCK_US);
	R32(p + 4) = a;
	p += 8;
	e = R32(TRACE_END);
	if (e <= p)
		p = R32(TRACE_RING);
	R32(TRACE_WRITE) = p;
	R32(TRACE_WRITE_COPY) = p;
	irq_restore(o);
	return p;
}

/* stock 0x1070: log the marker 0xDEADDEAD, a, b and the return address of the caller in the ring (the IRQs masked
 * around the three single pushes), then clear the logging flag.  Returns 0. */
uint32_t os_trace(uint32_t a, uint32_t b)
{
	uint32_t lr = (uint32_t)(uintptr_t)__builtin_return_address(0), o;

	os_ring_push2(0xDEADDEAD);
	o = irq_off();
	os_ring_push1(a);
	os_ring_push1(b);
	os_ring_push1(lr);
	R32(TRACE_ON) = 0;
	irq_restore(o);
	return 0;
}

void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_stations_heard(void);


#define FOREVER		0xFFFFFFFFu

/* stock 0xD4804BC8 (a ThreadX task, never returns): one ring scan under the mutex each time the semaphore is obtained; a failed wait is simply repeated,
 * the result of the mutex wait is not looked at */
void os_ring_task(void)
{
	for (;;) {
		if (ROM_TX(ROM_SEMAPHORE_GET, uint32_t (*)(uint32_t, uint32_t))(MEASURE_SEMAPHORE, FOREVER) != 0)
			continue;
		ROM_TX(ROM_MUTEX_GET, uint32_t (*)(uint32_t, uint32_t))(MEASURE_MUTEX, FOREVER);
		os_stations_heard();
		ROM_TX(ROM_MUTEX_PUT, uint32_t (*)(uint32_t))(MEASURE_MUTEX);
	}
}

/* stock 0xD480AFFC (void): acknowledges the private timer of the core (status register +0x60C of the peripheral block, whose base is in CP15 CBAR). */
void os_ptimer_ack(void)
{
	uint32_t base;

	__asm__ volatile("mrc p15, 4, %0, c15, c0, 0" : "=r"(base));
	R32(base + 0x60C) = 1;
}

/* stock 0x4500, 0x4510, 0x4520 (p): clear one word of the block p, at +4, +4 and +8 (entries of the table at 0x56364) */
void os_word4_clear_a(uint8_t *p)
{
	os_memset_std(p + 4, 0, 4);
}

void os_word4_clear_b(uint8_t *p)
{
	os_memset_std(p + 4, 0, 4);
}

void os_word8_clear(uint8_t *p)
{
	os_memset_std(p + 8, 0, 4);
}

/* stock 0x1EEC (p): copies the 0x16C bytes of defaults at CFG_POWER_NUMBERS to p + 4 */
void os_cmd_power_defaults(uint8_t *p)
{
	os_memcpy(p + 4, PTR(CFG_POWER_NUMBERS), 0x16C);
}

/* stock 0xD73C: short busy wait, 1000 turns of four instructions; the loop is kept in assembly so that a turn costs what it cost (the callers time hardware
 * with it). */
void os_spin(void)
{
	int32_t n = 999;

	__asm__ volatile("1:	sub	%0, %0, #1\n"
			 "	cmn	%0, #1\n"
			 "	bgt	1b" : "+r"(n) : : "cc");
}

/* stock 0xEAF0: always 1 (a callback of the table set up by 0xECFC) */
uint32_t os_one(void)
{
	return 1;
}
