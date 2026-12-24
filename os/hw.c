/* hw.c - buses, registers and small devices of the chip */
#include "map.h"
#include "firmware.h"
#include "open_calls.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x2EC4, 8 B: name given by os_timer_start */
const char s_onesec_2ec4[8] NAMED(0x2EC4) = "onesec";
/* 0x7AC0, 8 B: name given by os_hw_init */
const char s_hal_csu_7ac0[8] NAMED(0x7AC0) = "HAL CSU";

#define TX1(addr) ROM_TX(addr, uint32_t (*)(uint32_t))
#define TX2(addr) ROM_TX(addr, uint32_t (*)(uint32_t, uint32_t))

/* ------------------------------------------------------------------ 0x6F50 */
/* stock 0x6F50: take the ThreadX object at BUS_SEMAPHORE (ROM_SEMAPHORE_GET, wait forever); unless the mode a is already the
 * current one (word BUS_STATE), record it and set the RF switch registers SYS_REGS + 0x48 / 0xA8 and
 * BUS_PORT / REG_BUS_MODE for the mode 1..5.  Returns a for the current mode, the value left in r0 by the stock
 * else (0 for the modes 1 and 2, 0x82 for 3, 1 otherwise). */
uint32_t os_clk_mode(uint32_t a)
{
	const uint32_t g = SYS_REGS, h = PORT_REGS;
	uint32_t v;

	TX2(ROM_SEMAPHORE_GET)(BUS_SEMAPHORE, 0xFFFFFFFFu);
	v = R32(BUS_STATE);
	if (v == a)
		return v;
	R32(BUS_STATE) = a;
	if (a == 1) {
		R32(g + 0x48) = R32(g + 0x48) | 0x40;
		R32(h + 0x204) = (R32(h + 0x204) & 0x4000) ? 0x4358 : 0x358;
		R32(h + 0x200) = 0;
		return 0;
	}
	if (a == 2) {
		R32(g + 0x48) = R32(g + 0x48) & ~0x40u;
		R32(h + 0x204) = 0x54;
		R32(h + 0x200) = 0;
		return 0;
	}
	if (a == 3) {
		R32(g + 0x48) = R32(g + 0x48) & ~0x40u;
		R32(h + 0x204) = 0x82;
		R32(h + 0x200) = 0xA;
		return 0x82;
	}
	if (a == 4) {
		R32(g + 0x48) = R32(g + 0x48) & ~0x40u;
		R32(g + 0xA8) = R32(g + 0xA8) | 4;
		R32(h + 0x204) = 0xB50;
		R32(h + 0x200) = 1;
		return 1;
	}
	if (a == 5) {
		R32(g + 0x48) = R32(g + 0x48) & ~0x40u;
		R32(g + 0xA8) = R32(g + 0xA8) & ~4u;
		R32(h + 0x204) = 0xB50;
		R32(h + 0x200) = 1;
	}
	return 1;
}

/* until the last word has left the bus */
static __attribute__((noinline)) void bus_idle(void)
{
	while (R32(BUS_BUSY) & 0x1C7)
		;
}

/* the common tail of the 0x778C family: the bus idle, its ThreadX object BUS_SEMAPHORE is given back (ROM_SEMAPHORE_PUT) */
static inline void hw_xfer_done(void)
{
	bus_idle();
	TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
}

/* ------------------------------------------------------------------ 0x778C */
/* stock 0x778C: mode 4 (os_clk_mode), the word a to BUS_ADDR, then the low byte of BUS_DATA as result once
 * the transfer is done. */
uint32_t os_hw_xfer_byte(uint32_t a)
{
	uint32_t r;

	os_clk_mode(4);
	R32(BUS_ADDR) = a;
	r = R32(BUS_DATA) & 0xFF;
	hw_xfer_done();
	return r;
}

/* ------------------------------------------------------------------ 0x7654 */
/* stock 0x7654: one byte of the serial flash (READ, 3).  Mode 3, the command 0x402 | 64 * (word FLASH_ADDR_BYTES) to BUS_CTRL, then BUS_DATA gets 3, the three
 * bytes of a (the top one only for the value 3 of that word) and a read back of its low byte (the result); bounded
 * wait (10000 reads) for bit 10 of BUS_CTRL to clear, then os_hw_xfer_done. */
uint32_t os_flash_read_byte(uint32_t a)
{
	uint32_t m, r, n;

	os_clk_mode(3);
	m = R32(FLASH_ADDR_BYTES);
	R32(BUS_CTRL) = 0x402 | (m << 6);
	R32(BUS_DATA) = 3;
	if (m == 3)
		R32(BUS_DATA) = (a >> 16) & 0xFF;
	R32(BUS_DATA) = (a >> 8) & 0xFF;
	R32(BUS_DATA) = a & 0xFF;
	r = R32(BUS_DATA) & 0xFF;
	n = 0x2710;
	do {
		uint32_t s = R32(BUS_CTRL);

		n--;
		if (!(s & 0x400) || n == 0)
			break;
	} while (1);
	hw_xfer_done();
	return r;
}

/* ------------------------------------------------------------------ 0x75A4 */
/* stock 0x75A4: one word of the serial flash: as os_flash_read_byte but the command is 0x402 | (64 * m + 0xC0) and the result packs the four bytes read
 * back from BUS_DATA (first one lowest) into a word with the last read in the low byte. */
uint32_t os_flash_read_word(uint32_t a)
{
	uint32_t m, w0, w1, w2, w3, n;

	os_clk_mode(3);
	m = R32(FLASH_ADDR_BYTES);
	R32(BUS_CTRL) = 0x402 | ((m << 6) + 0xC0);
	R32(BUS_DATA) = 3;
	if (m == 3)
		R32(BUS_DATA) = (a >> 16) & 0xFF;
	R32(BUS_DATA) = (a >> 8) & 0xFF;
	R32(BUS_DATA) = a & 0xFF;
	w0 = R32(BUS_DATA);
	w1 = R32(BUS_DATA);
	w2 = R32(BUS_DATA);
	w3 = R32(BUS_DATA);
	w1 = (w1 & 0xFF) | ((w0 & 0xFF) << 8);
	w2 = (w2 & 0xFF) | (w1 << 8);
	w3 = (w3 & 0xFF) | (w2 << 8);
	n = 0x2710;
	do {
		uint32_t s = R32(BUS_CTRL);

		n--;
		if (!(s & 0x400) || n == 0)
			break;
	} while (1);
	hw_xfer_done();
	return w3;
}

/* ------------------------------------------------------------------ 0x7A20 */
/* stock 0x7A20: create the ThreadX object BUS_SEMAPHORE (ROM_SEMAPHORE_CREATE: name at 0x7AC0, count 1, size 0x20), word FLASH_ADDR_BYTES = 2,
 * mode 3, then the same register dialogue as os_flash_read_byte with the bytes 0xAB, 0 (the second only when the word is
 * 3), 0, 1; the byte read back goes to the word FLASH_IDENTITY.  Returns what the ROM give-back returns. */
uint32_t os_hw_init(void)
{
	uint32_t m, r, n;

	ROM_TX(ROM_SEMAPHORE_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t))(BUS_SEMAPHORE, 0x7AC0, 1, 0x20);
	R32(FLASH_ADDR_BYTES) = 2;
	os_clk_mode(3);
	m = R32(FLASH_ADDR_BYTES);
	R32(BUS_CTRL) = 0x402 | (m << 6);
	R32(BUS_DATA) = 0xAB;
	if (m == 3)
		R32(BUS_DATA) = 0;
	R32(BUS_DATA) = 0;
	R32(BUS_DATA) = 1;
	r = R32(BUS_DATA) & 0xFF;
	n = 0x2710;
	do {
		uint32_t s = R32(BUS_CTRL);

		n--;
		if (!(s & 0x400) || n == 0)
			break;
	} while (1);
	bus_idle();
	n = TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
	R32(FLASH_IDENTITY) = r;
	return n;
}

/* ------------------------------------------------------------------ 0x2E3C */
/* stock 0x2E3C: create the periodic timer "onesec" on the object SECOND_TIMER (ROM_TIMER_CREATE, eight arguments: object, name 0x2EC4,
 * expiry function 0x2CEC, input 0, initial and reschedule ticks 0x419, auto-activate 1, control block size 0x30: the ROM
 * reads exactly these four stack words), tell 0xD480A574 (via the veneer 0x43F50) about the object, then latch the tick CLOCK_US in the word TICK_LAST and set the
 * bits 0x4001A2 of the word TICK_STATE, mirrored (masked) in REG_INTR_ENABLE.  Returns TICK_STATE. */
uint32_t os_timer_start(void)
{
	uint32_t m;

	ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(
		SECOND_TIMER, 0x2EC4, AT_PERIODIC_IRQ, 0, 0x419, 0x419, 1, 0x30);
	((uint32_t (*)(uint32_t, uint32_t))os_timer_core_exclude)(SECOND_TIMER, 2);
	R32(TICK_LAST) = R32(CLOCK_US);
	m = R32(TICK_STATE) | 0x4001A2;
	R32(TICK_STATE) = m;
	R32(REG_INTR_ENABLE) = m & 0x4001A2;
	return TICK_STATE;
}

/* ------------------------------------------------------------------ 0xE504 */
/* stock 0xE504: write the command e (byte) / d / b / c of the channel a (0..) to the four register banks at
 * COPY_REGS.. (COPY_REGS + 4 * a: d, +0x10: c, +0x20: b, +0x40: 0x841300 | e << 24) and wait for the status
 * bit 0 of REG_COPY_DONE + 4 * a, clear it.  d = 0 only counts the word COUNT_COPY_EMPTY (returns its address).  Channel 3
 * also holds the object COPY_MUTEX (ROM_MUTEX_GET before, ROM_MUTEX_PUT after, which returns); the other channels
 * return the status register address. */
uint32_t os_chan_cmd_bank0(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	const uint32_t g = REG_COPY_FROM;

	if (d == 0) {
		R32(COUNT_COPY_EMPTY) = R32(COUNT_COPY_EMPTY) + 1;
		return COUNT_COPY_EMPTY;
	}
	if (a == 3)
		TX2(ROM_MUTEX_GET)(COPY_MUTEX, 0xFFFFFFFFu);
	R32(g + 4 * a) = c;
	R32(g + 0x10 + 4 * a) = b;
	R32(g - 0x10 + 4 * a) = d;
	R32(g + 0x30 + 4 * a) = 0x841300 | (e << 24);
	while (!(R32(g + 0x90 + 4 * a) & 1))
		;
	R32(g + 0x90 + 4 * a) = 0;
	if (a != 3)
		return g + 0x90 + 4 * a;
	return TX1(ROM_MUTEX_PUT)(COPY_MUTEX);
}

/* stock 0xD480766C (D48 image): the register REG_TIMER_LOAD gets a; returns a. */
uint32_t os_reg_put_640(uint32_t a)
{
	R32(REG_TIMER_LOAD) = a;
	return a;
}

/* stock 0xD4802FA4 (D48 image): the byte at NODE_SCHED gets 2; returns 2. */
uint32_t os_nodes_wake(void)
{
	R8(NODE_SCHED) = 2;
	return 2;
}

/* stock 0x5608: RADIO_AGAIN. Returns 0. */
uint32_t os_cmd_radio_again(void)
{
	R32(RADIO_AGAIN) = 1;
	return 0;
}

/* stock 0xD480B03C (D48 image): set bit 0 of the word at the private peripheral base (coprocessor 15 c15, c0, 0,
 * op1 4); returns the base. */
uint32_t os_periph_set(void)
{
	uint32_t base;

	__asm__ volatile("mrc p15, 4, %0, c15, c0, 0" : "=r"(base));
	R32(base) = R32(base) | 1;
	return base;
}

/* stock 0xD480B0A4 (D48 image): the nibble v (bits 0..3 of b) shifted by 4 * (a & 3) to the word +0xC of the private
 * peripheral base (coprocessor 15 c15, c0, 0, op1 4).  Returns 4 * (a & 3). */
uint32_t os_periph_put(uint32_t a, uint32_t b)
{
	uint32_t base, s = (a & 3) << 2;

	__asm__ volatile("mrc p15, 4, %0, c15, c0, 0" : "=r"(base));
	R32(base + 0xC) = (b & 0xF) << s;
	return s;
}

/* stock 0xD4806D48 (D48 image): the shortest window of the queue n, slots. Returns the address of its registers less 0xA0. */
uint32_t os_cw_min_set(uint32_t n, uint32_t v)
{
	uint32_t p = MAC_REGS + (n << 3);

	R32(REG_CW_MIN(0) - MAC_REGS + p) = v;
	return p;
}

/* stock 0xD4806D68 (D48 image): the longest one, the same way */
uint32_t os_cw_max_set(uint32_t n, uint32_t v)
{
	uint32_t p = MAC_REGS + (n << 3);

	R32(REG_CW_MAX(0) - MAC_REGS + p) = v;
	return p;
}

/* stock 0xD480986C: the address a and the size b of the report in the host. Returns a. */
uint32_t os_mu_report_place(uint32_t a, uint32_t b)
{
	R32(MU_HOST_REPORT) = a;
	R32(MU_HOST_REPORT_BYTES) = b;
	return a;
}

/* ---- indirect register access of the RF/baseband banks (0x70A0 read, 0x73B4 write) and the small functions built on them, rewritten in C. The
 * ThreadX mutex BUS_SEMAPHORE is taken by os_clk_mode and given back through the ROM (ROM_SEMAPHORE_PUT) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x44A3C, 16 B: four bank pointers, indexed by the high nibble of the address - 1 */
const uint32_t bank_rtb_44a3c[4] NAMED(0x44A3C) = {
	0xA0010400, 0xA0014400, 0xA0018400, 0xA001C400
};
/* 0x44A4C, 16 B: pointer table of the banks 0 and 10.. */
const uint32_t bank_ptb_44a4c[4] NAMED(0x44A4C) = {
	0xA0010000, 0xA0014000, 0xA0018000, 0xA001C000
};

#define RTB 0x44A3Cu		/* table of four bank pointers (words), indexed by the high nibble of the address - 1 */
#define PTB 0x44A4Cu		/* pointer table of the banks 0 and 10.. */
#define MTB 0x59090u		/* table of the bank offsets */

static inline void give(void)
{
	TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
}

/* ------------------------------------------------------------------ 0x70A0 */
/* stock 0x70A0: read the 8-bit register a (bank = bits 8..11, +0x1000 per extra page).  With the word BUS_MAPPED set the
 * banks are memory mapped (pointer tables FLASH_IDENTITY.., 0x44A4C.., 0x59090..; a >= 0xA0010000 reads the address itself),
 * else the bus BUS_DATA / 0x228 is used under the ThreadX mutex (os_clk_mode(1)). */
uint32_t os_reg_read(uint32_t a)
{
	uint32_t hi = (a & 0xF00) >> 8, lo = a & 0xFF, r8 = a & 0xF00, r6 = a, r1, r7;

	if (R32(BUS_MAPPED) != 0) {
		if (a >= 0xA0010000u)
			return R32(a) & 0xFF;
		if (a >= 0x1100) {
			if (hi >= 5)
				return 0;
			return R32(R32(RTB + 4 * hi - 4) + 4 * lo + 0xFFFFFC00u + (((a >> 12) & 0xF) << 10)) & 0xFF;
		}
		if (hi == 0)
			return R32(R32(PTB) + 4 * lo) & 0xFF;
		if (hi < 5)
			return R32(R32(RTB + 4 * hi - 4) + (lo << 2) + (R32(MTB + 4 * hi - 4) << 10)) & 0xFF;
		if (hi < 0xA)
			return 0;
		return R32(R32(PTB + 4 * (hi - 0xA)) + 4 * lo) & 0xFF;
	}
	if (a >= 0x1100) {
		uint32_t n = a >> 12, sb;

		if (n == 0)
			n = 1;
		sb = ((n - 1) & 3) << 4;
		r8 = hi;
		if (hi == 5) {
			os_clk_mode(1);
			R32(BUS_ADDR) = 0x11;
			R32(BUS_DATA) = sb | 3;
			bus_idle();
			give();
			for (r7 = 2; r7 <= 4; r7++) {
				os_clk_mode(1);
				R32(BUS_ADDR) = 0xFE | (r7 << 8);
				R32(BUS_DATA) = 0x11;
				bus_idle();
				give();
				os_clk_mode(1);
				R32(BUS_ADDR) = 0xFF | (r7 << 8);
				R32(BUS_DATA) = sb | 3;
				bus_idle();
				give();
			}
		} else if (hi < 5) {
			if (hi == 1) {
				os_clk_mode(1);
				R32(BUS_ADDR) = 0x11;
				R32(BUS_DATA) = sb | 3;
				bus_idle();
				give();
			} else {
				os_clk_mode(1);
				R32(BUS_ADDR) = 0xFE | (hi << 8);
				R32(BUS_DATA) = 0x11;
				bus_idle();
				give();
				os_clk_mode(1);
				R32(BUS_ADDR) = 0xFF | (hi << 8);
				R32(BUS_DATA) = sb | 3;
				bus_idle();
				give();
			}
		}
		r6 = a & 0xFFF;
	}
	if (r6 < 0x500) {
		os_clk_mode(1);
		R32(BUS_ADDR) = r6;
		r6 = R32(BUS_DATA) & 0xFF;
		bus_idle();
		give();
		return r6;
	}
	if (r8 < 0xA00)
		return 0;
	r1 = r8 - 0xA00;
	r6 &= 0xFF;
	if (r1 == 0) {
		os_clk_mode(1);
		R32(BUS_ADDR) = r6;
		r6 = R32(BUS_DATA) & 0xFF;
		bus_idle();
		give();
		return r6;
	}
	if (r1 != 0x100 && r1 != 0x200 && r1 != 0x300)
		return 0;
	r7 = r1 + 0x100;
	os_clk_mode(1);
	R32(BUS_ADDR) = r7 | 0xFE;
	R32(BUS_DATA) = r6;
	bus_idle();
	give();
	os_clk_mode(1);
	R32(BUS_ADDR) = r7 | 0xFF;
	r6 = R32(BUS_DATA) & 0xFF;
	bus_idle();
	give();
	return r6;
}
/* ------------------------------------------------------------------ 0x73B4 */
/* stock 0x73B4: write v to the register a (the access path of os_reg_read; the banks 5 write the four pointer
 * copies, the register 0x11 of the low banks also the two byte pairs at 0x59090..).  r0 is the junk the stock
 * leaves (offset or pointer), kept for the tail-calling callers. */
uint32_t os_reg_write(uint32_t a, uint32_t v)
{
	uint32_t hi = (a & 0xF00) >> 8, lo = a & 0xFF, off, r4, r5, r6, r7, r0, x;

	if (R32(BUS_MAPPED) == 0) {
		os_clk_mode(1);
		R32(BUS_ADDR) = a;
		R32(BUS_DATA) = v;
		bus_idle();
		return TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
	}
	if (a >= 0xA0010000u) {
		R32(a & ~3u) = v;
		return a & ~3u;
	}
	r4 = R32(RTB + 0xC);
	r5 = R32(RTB + 8);
	r6 = R32(RTB + 4);
	r7 = R32(RTB);
	if (a >= 0x1100) {
		off = 0xFFFFFC00u + (((a >> 12) & 0xF) << 10);
		if (hi == 5) {
			R32(r7 + 4 * lo + off) = v;
			R32(r6 + 4 * lo + off) = v;
			R32(r5 + 4 * lo + off) = v;
			R32(r4 + 4 * lo + off) = v;
			return off;
		}
		if (hi > 5)
			return off;
		R32(R32(RTB + 4 * hi - 4) + 4 * lo + off) = v;
		return off;
	}
	if (a < 0x100) {
		if (lo == 0x11) {
			x = (v >> 4) & 3;
			R32(MTB) = x;
			R32(MTB + 4) = x;
			R32(MTB + 8) = x;
			R32(MTB + 0xC) = x;
			return MTB + 0xC;
		}
		R32(R32(PTB) + 4 * lo) = v;
		R32(R32(PTB + 4) + 4 * lo) = v;
		R32(R32(PTB + 8) + 4 * lo) = v;
		r0 = R32(PTB + 0xC);
		R32(r0 + 4 * lo) = v;
		return r0;
	}
	r0 = lo << 2;
	if (a < 0x500) {
		off = r0 + (R32(MTB + 4 * hi - 4) << 10);
		R32(R32(RTB + 4 * hi - 4) + off) = v;
		return off;
	}
	if (hi == 5) {
		R32(r7 + r0 + (R32(MTB) << 10)) = v;
		R32(r6 + r0 + (R32(MTB + 4) << 10)) = v;
		R32(r5 + r0 + (R32(MTB + 8) << 10)) = v;
		off = r0 + (R32(MTB + 0xC) << 10);
		R32(r4 + off) = v;
		return off;
	}
	if (hi < 0xA)
		return r0;
	r0 = hi - 0xA;
	if (lo == 0x11) {
		R32(MTB + 4 * r0) = (v >> 4) & 3;
		return r0;
	}
	r0 = R32(PTB + 4 * r0);
	R32(r0 + 4 * lo) = v;
	return r0;
}

/* ------------------------------------------------------------------ users of the register access */
/* stock 0x2F20: the register a with the bits of the mask m replaced by those of v (m & v). */
uint32_t os_reg_field_set(uint32_t a, uint32_t m, uint32_t v)
{
	uint32_t r = os_reg_read(a) & ~m;

	return os_reg_write(a, (m & v) | r);
}

/* stock 0x82D4: the register a with the bits of b set (low byte). */
uint32_t os_reg_or(uint32_t a, uint32_t b)
{
	return os_reg_write(a, (os_reg_read(a) | b) & 0xFF);
}

/* stock 0x82F8: the register a with the bits of b cleared. */
uint32_t os_reg_bic(uint32_t a, uint32_t b)
{
	return os_reg_write(a, os_reg_read(a) & ~b);
}

/* stock 0x7578: write the list of {register, value} halfword pairs at p up to the pair {0xFF, 0xFF}; returns 0xFF. */
uint32_t os_reg_list_play(const uint16_t *p)
{
	uint32_t a, v;

	for (;;) {
		a = p[0];
		v = p[1];
		p += 2;
		if (a == 0xFF && v == 0xFF)
			return 0xFF;
		os_reg_write(a, v);
	}
}

/* stock 0x8360: os_reg_list_play of the list LIST_TUNE when the halfword at +0xA of p is below 3, else of LIST_TUNE_REV3. */
uint32_t os_reg_list_pick(const uint8_t *p)
{
	if (*(const volatile uint16_t *)(p + DEV_REVISION) < 3)
		return os_reg_list_play((const uint16_t *)LIST_TUNE);
	return os_reg_list_play((const uint16_t *)LIST_TUNE_REV3);
}

/* stock 0x13B68: the low two bits of the registers 0xA1B, 0xB1B, 0xC1B, 0xD1B set to those of a. */
uint32_t os_reg_low2(uint32_t a)
{
	uint32_t m = a & 3, r;

	r = os_reg_read(0xA1B) & 0xFC;
	os_reg_write(0xA1B, m | r);
	r = os_reg_read(0xB1B) & 0xFC;
	os_reg_write(0xB1B, m | r);
	r = os_reg_read(0xC1B) & 0xFC;
	os_reg_write(0xC1B, m | r);
	r = os_reg_read(0xD1B) & 0xFC;
	return os_reg_write(0xD1B, m | r);
}

/* stock 0xD780: describe the chip into the record p: halfwords +0xA (low byte), +8 (high half), +0xC (bits 8..13) of the
 * register SYS_REGS + 0x18, the word +0x18 of the register 0x8000A814, then the banks 0 / 1 (+0x12 / +0x14) and the
 * registers 0 / 1 (+0xE / +0x10); returns the last. */
uint32_t os_chip_info(uint8_t *p)
{
	uint32_t v = R32(REG_CHIP_ID);

	*(volatile uint16_t *)(p + DEV_REVISION) = v & 0xFF;
	*(volatile uint16_t *)(p + 8) = v >> 16;
	*(volatile uint16_t *)(p + 0xC) = (v >> 8) & 0x3F;
	*(volatile uint32_t *)(p + 0x18) = R32(MAC_REGS + 0x814);
	*(volatile uint16_t *)(p + 0x12) = os_bank_read(0);
	*(volatile uint16_t *)(p + 0x14) = os_bank_read(1);
	*(volatile uint16_t *)(p + 0xE) = os_reg_read(0);
	v = os_reg_read(1);
	*(volatile uint16_t *)(p + 0x10) = v;
	return v;
}

/* ------------------------------------------------------------------ 0xD4807ECC */
static inline int state_ok(uint32_t r0, uint32_t r2)
{
	return r0 == 0x2006E2 || r0 == 0x6E2 || (r0 == 0x2006E2 + 0x3400000 && r2 == 0);
}

#define TIMED_OUT 0

/* stock 0xD4807ECC (D48 image): wait (at most 0x7D0 ticks of the counter CLOCK_US) for the state word 0x8000A890 to read 0x2006E2 / 0x6E2
 * (or 0x34006E2 with the word 0x8000B0C0 zero), 200 units of delay (os_delay), then wait again (at most 0x1F4 ticks).  Returns 1
 * when the second wait succeeds, else 0 (also when the first one times out). */
uint32_t os_state_wait(void)
{
	uint32_t t0, r0, r2, t;

	t0 = R32(CLOCK_US);
	r0 = R32(MAC_REGS + 0x890);
	r2 = R32(REG_BEACON_MAP);
	while (!state_ok(r0, r2)) {
		r0 = R32(MAC_REGS + 0x890);
		t = R32(CLOCK_US);
		if (t - t0 > 0x7D0)
			return TIMED_OUT;
	}
	os_delay(0xC8);
	t0 = R32(CLOCK_US);
	r0 = R32(MAC_REGS + 0x890);
	r2 = R32(REG_BEACON_MAP);
	while (!state_ok(r0, r2)) {
		r0 = R32(MAC_REGS + 0x890);
		t = R32(CLOCK_US);
		if (t - t0 > 0x1F4)
			return TIMED_OUT;
	}
	return 1;
}

/* ------------------------------------------------------------------ 0xD480630C */
/* stock 0xD480630C (D48 image): write the register triple (a, b, c) to REG_PAIRS_INDEX / REG_PAIRS_LOW / REG_PAIRS_HIGH and read the last two back after a
 * 1000-pass delay (os_spin), up to ten times, until both read back unchanged.  Returns 1 then, else 0. */
uint32_t os_pair_reg_write(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t k;

	R32(REG_PAIRS_INDEX) = a;
	R32(REG_PAIRS_HIGH) = c;
	R32(REG_PAIRS_LOW) = b;
	for (k = 0; k < 10; k++) {
		os_spin();
		if (R32(REG_PAIRS_LOW) == b && R32(REG_PAIRS_HIGH) == c)
			return 1;
	}
	return TIMED_OUT;
}

/* ------------------------------------------------------------------ 0xE638 */
/* stock 0xE638: os_pair_reg_write(i, 0, 0) for the 320 values i, then the word REG_PAIRS_CTRL = 0x30B000.  Returns 0x30B000. */
uint32_t os_pair_regs_clear(void)
{
	uint32_t i;

	for (i = 0; i < 0x140; i++)
		os_pair_reg_write(i, 0, 0);
	R32(REG_PAIRS_CTRL) = 0x30B000;
	return 0x30B000;
}

/* ------------------------------------------------------------------ 0x7AC8 */
/* stock 0x7AC8 (a, buf, n): read n bytes of the serial window BUS_CTRL / BUS_DATA in chunks of 4: os_clk_mode(3); per chunk (IRQs masked) the
 * command word 0x402 | ((chunk + the word FLASH_ADDR_BYTES) << 6) - 0x40 goes to BUS_CTRL, the code 3 (the byte a >> 16 instead when the mode word is 3), a >> 8
 * and a & 0xFF to BUS_DATA, the chunk bytes are read from BUS_DATA into buf, the busy bit 0x400 of BUS_CTRL is awaited (at most 10000 reads), the
 * mask is restored, os_delay(2) runs and a advances by the chunk.  At the end the bits 0x1C7 of BUS_BUSY are awaited to clear and the ROM service
 * ROM_SEMAPHORE_PUT(BUS_SEMAPHORE) runs.  Returns 0. */
uint32_t os_spi_read(uint32_t a, uint32_t buf, uint32_t n)
{
	uint32_t cnt = 0, c, o, m, t, k, v;

	os_clk_mode(3);
	while (n != 0) {
		if (n > 4) {
			c = 4;
			n -= 4;
		} else {
			c = n;
			n = 0;
		}
		o = cpsr_read();
		cpsr_write_c(o | 0xC0);
		m = R32(FLASH_ADDR_BYTES);
		R32(BUS_CTRL) = 0x402 | (((c + m) << 6) - 0x40);
		R32(BUS_DATA) = 3;
		if (m == 3)
			R32(BUS_DATA) = (a >> 16) & 0xFF;
		R32(BUS_DATA) = (a >> 8) & 0xFF;
		R32(BUS_DATA) = a & 0xFF;
		if (c != 0) {
			k = c & 1;
			if (k != 0) {
				R8(buf + cnt) = (uint8_t)R32(BUS_DATA);
				cnt++;
			}
			while (k < c) {
				R8(buf + cnt) = (uint8_t)R32(BUS_DATA);
				t = R32(BUS_DATA);
				k += 2;
				R8(buf + cnt + 1) = (uint8_t)t;
				cnt += 2;
			}
		}
		for (k = 10000; k != 0 && (R32(BUS_CTRL) & 0x400) != 0; k--)
			;
		cpsr_write_c(o);
		os_delay(2);
		a += c;
	}
	do {
		v = R32(BUS_BUSY);
	} while ((v & 0x1C7) != 0);
	TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
	return 0;
}
/* stock 0xACF0: the SoC register REG_RADIO_CTRL_3 (saved) gets bit 12 cleared and bit 28 set, a 1-unit delay (os_delay), then bit 12
 * set (bit 28 kept), a second delay, then the saved value back.  Returns the result of the last delay. */
uint32_t os_strobe(void)
{
	uint32_t s = R32(REG_RADIO_CTRL_3), t;

	t = (s & ~0x1000u) | 0x10000000u;
	R32(REG_RADIO_CTRL_3) = t;
	os_delay(1);
	R32(REG_RADIO_CTRL_3) = t | 0x1000;
	t = os_delay(1);
	R32(REG_RADIO_CTRL_3) = s;
	return t;
}

/* stock 0xACB0: when the word TEMP_BASE_STALE is set, the word +8 takes os_temp_base_read() (a reading), the flag is cleared and a 10-unit delay
 * follows; then os_temp_read() minus the word +8, plus 0x200, is returned. */
uint32_t os_temp_diff(void)
{
	if (R32(TEMP_BASE_STALE) != 0) {
		R32(TEMP_BASE) = os_temp_base_read();
		R32(TEMP_BASE_STALE) = 0;
		os_delay(10);
	}
	return os_temp_read() - R32(TEMP_BASE) + 0x200;
}

/* OS_CFLAGS: -fno-jump-tables -fno-tree-switch-conversion */

typedef uint32_t (*f0_t)(void);
typedef uint32_t (*f1_t)(uint32_t);
typedef uint32_t (*f2_t)(uint32_t, uint32_t);

/* stock 0xBDB0: keep the register 0x2D of the bus at a: when the word CAL_LOADED is set and the current value (os_hw_xfer_byte)
 * is within 9 below / 9 above a, return value - a + 9 (<= 0x12); else write a (os_hw_put) and, when the
 * word PHY_UP is 1 and the halfword CHIP_REVISION is above 1, wait (0xD6E0, 2) and tail-call 0x14D40.  Returns the
 * value left in r0 on each path. */
uint32_t os_hw_trim(uint32_t a)
{
	uint32_t r;

	if (R32(CAL_LOADED) != 0) {
		r = os_hw_xfer_byte(0x2D) - a + 9;
		if (r <= 0x12)
			return r;
	}
	os_hw_put(0x2D, a);
	r = R32(PHY_UP);
	if (r != 1)
		return r;
	r = *(volatile uint16_t *)(CHIP_REVISION);
	if (r <= 1)
		return r;
	os_delay(2);
	return os_cal_all();
}

/* ------------------------------------------------------------------ 0x645C */
/* stock 0x645C: read n bytes through os_flash_read_byte from the addresses a, a + 1 .. into the buffer p.  Returns the last
 * byte read (a when n = 0). */
uint32_t os_hw_read(uint32_t a, uint8_t *p, uint32_t n)
{
	uint32_t r = a;

	while (n != 0) {
		r = os_flash_read_byte(a);
		*p++ = (uint8_t)r;
		a++;
		n--;
	}
	return r;
}

/* stock 0x5860: a command p: the address of the first interface (+ 8), CFG_RATES (+ 0xE), the channel (+ 4), the distance of the farthest station (+ 6).
 * Returns 0. */
uint32_t os_cfg_mac_addr(const uint8_t *p)
{
	os_copy6(p + 8, (uint8_t *)(CFG_BSSID));
	R32(REG_BSSID) = R32(CFG_BSSID);
	R32(REG_BSSID_2) = *(volatile uint16_t *)(CFG_BSSID_2);
	os_memcpy((uint8_t *)(CFG_RATES), p + 0xE, 12);
	*(volatile uint16_t *)(CFG_CHANNEL) = *(const volatile uint16_t *)(p + 4);
	os_timing(*(const volatile uint16_t *)(p + 6));
	R32(RADIO_AGAIN) = 1;
	return 0;
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x460EE, 20 B: list for os_hw_list_play, halfword +0xA >= 3 */
const uint16_t hw_list_460ee[10] NAMED(0x460EE) = {
	0x002C, 0x0034, 0x0030, 0x0071, 0x0049, 0x0011, 0x0052, 0x00FF, 0x00FF, 0x00FF
};
/* 0x46102, 14 B: list for os_hw_list_play, else */
const uint16_t hw_list_46102[7] NAMED(0x46102) = {
	0x002C, 0x0034, 0x0030, 0x0071, 0x0052, 0x00FF, 0x00FF
};

typedef uint32_t (*f1_t)(uint32_t);

/* ------------------------------------------------------------------ 0x77CC / 0x7808 */
/* b to the register a of the chip behind the bus */
static void bus_put(uint32_t a, uint32_t b)
{
	R32(BUS_ADDR) = a;
	R32(BUS_DATA) = b;
	bus_idle();
}

/* stock 0x77CC: as os_hw_xfer_byte for the register a, that gets b. Returns what the ROM answers. */
uint32_t os_hw_put(uint32_t a, uint32_t b)
{
	os_clk_mode(4);
	bus_put(a, b);
	return TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
}

/* stock 0x7808: the same for each pair of halfwords of the list at p up to {0xFF, 0xFF}. */
uint32_t os_hw_list_play(const uint16_t *p)
{
	os_clk_mode(4);
	for (; p[0] != 0xFF || p[1] != 0xFF; p += 2)
		bus_put(p[0], p[1]);
	bus_idle();
	return TX1(ROM_SEMAPHORE_PUT)(BUS_SEMAPHORE);
}

/* stock 0xBD94: os_hw_list_play of the list LIST_PORT_REV3 when the halfword +0xA of p is 3 or more, else of LIST_PORT. */
uint32_t os_hw_list_pick(const uint8_t *p)
{
	if (*(const volatile uint16_t *)(p + DEV_REVISION) < 3)
		return os_hw_list_play((const uint16_t *)LIST_PORT);
	return os_hw_list_play((const uint16_t *)LIST_PORT_REV3);
}
