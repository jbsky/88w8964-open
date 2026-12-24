/* cal_temp.c - radio calibration: temperature, power and the gains that follow them */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- 0x11D60 (clears the tables of the power code) and 0xC26C (period of the temperature step) */

uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
void os_temp_track(void);


/* stock 0x11D60: clears six flag bytes, then thirteen table blocks (the stock calls 0xD480A6C6, its memset with the value 0); returns what the last one returns */
uint32_t os_tables_clear(void)
{
	R8(BAND_SLOTS) = 0;
	R8(BAND_SLOT_1) = 0;
	R8(BAND_SLOTS_MASK) = 0;
	R8(CRYSTAL_SLOTS) = 0;
	R8(CRYSTAL_SLOT_1) = 0;
	R8(CRYSTAL_SLOTS_MASK) = 0;
	os_memset_lib(PTR(CAL_47), 0x544, 0);
	os_memset_lib(PTR(CAL_CLEARED_1), 0x3C, 0);
	os_memset_lib(PTR(CAL_48), 0x544, 0);
	os_memset_lib(PTR(CAL_CLEARED_2), 0xE4, 0);
	os_memset_lib(PTR(CAL_45), 0x2A4, 0);
	os_memset_lib(PTR(CAL_49), 0x74, 0);
	os_memset_lib(PTR(CAL_4B), 0xE4, 0);
	os_memset_lib(PTR(CAL_RANGES), 0x218, 0);
	os_memset_lib(PTR(CAL_CLEARED_3), 0xE0, 0);
	os_memset_lib(PTR(CAL_CLEARED_4), 0x310, 0);
	os_memset_lib(PTR(CAL_RATES), 0x12D80, 0);
	os_memset_lib(PTR(CAL_4A), 0x1D0, 0);
	return os_memset_lib(PTR(CAL_55), 0x1D8, 0);
}
/* stock 0xC26C: notes the clock of this call and the time since the previous one, counts the call, then runs the temperature step */
void os_temp_period(void)
{
	uint32_t now, old;

	now = R32(CLOCK_US);
	R32(TEMP_CALL_NOW) = now;
	old = R32(TEMP_CALL_AT);
	R32(TEMP_CALL_AT) = now;
	R32(TEMP_PERIOD) = now - old;
	R32(COUNT_TEMP_CALLS) = R32(COUNT_TEMP_CALLS) + 1;
	os_temp_track();
}

/* ---- 0xBE5C (the periodic temperature / power calibration step: probe, four chain registers, the soft float window and the cubic that sets
 * register 0x2D) */

uint32_t os_temp_base_read(void);
uint32_t os_temp_read(void);
uint32_t os_delay(uint32_t n);
uint32_t os_blk32_get(uint32_t d);
uint32_t os_blk16_get(uint32_t d);
uint32_t os_rate_copy(const uint8_t *p, uint8_t *d, uint32_t i);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_u2f(uint32_t x);
uint32_t os_i2f(uint32_t x);
uint64_t os_f2d(uint32_t x);
uint32_t os_d2f(uint32_t lo, uint32_t hi);
uint32_t os_f2u(uint32_t x);
uint32_t os_fadd(uint32_t a, uint32_t b);
uint32_t os_fmul(uint32_t a, uint32_t b);
uint64_t os_dmul(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint64_t os_dadd(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint32_t os_dround(uint32_t lo, uint32_t hi);
uint32_t os_rpc_call(uint32_t a, uint32_t b);
uint32_t os_hw_xfer_byte(uint32_t a);
uint32_t os_hw_put(uint32_t a, uint32_t b);
uint32_t os_cal_all(void);

#define SLOPE   (TEMP_ROW - 8)       /* four halfwords: the slope of each chain */

#define F30     0x41F00000u     /* 30.0f */
#define F15     0x41700000u     /* 15.0f */

/* the four chains: each row from os_rate_copy(DEV, ROW, i); with row byte +3 m and the 16 bit value w of BUF32 +0xD /
 * +0xE kept at TRK + 0x60 / + 0x5C: bit 0 of the flags: (r6 - w) * m / row byte (+1 when the halfword +6 is below r6, signed
 * compare, else +2), clamped to -13..13, written as (q + 0x20) & 0x3F | 0x40 to the register 0x3084 | (0x100 + i << 8); without
 * the bit the value is 0x60.  Bit 1: the slope halfword i = ((r6 - w) * m / row byte +4) << 4, else 0. */
static void chains(uint32_t r6)
{
	uint32_t i, r, w, m, a, v;
	int32_t q;

	for (i = 0; i <= 3; i++) {
		if (os_rate_copy((const uint8_t *)DEV_STATE, (uint8_t *)TEMP_ROW, i) == 0)
			continue;
		m = R8(TEMP_ROW + 3);
		R32(TEMP_FACTOR) = m;
		w = R8(TEMP_BLOCK + 0xE);
		w = R8(TEMP_BLOCK + 0xD) | (w << 8);
		R32(TEMP_REF) = w;
		a = 0x3084 | ((i << 8) + 0x100);
		if (R8(TEMP_FLAGS) & 1) {
			v = R8(TEMP_ROW + 1);
			R32(TEMP_DIVIDER_LOW) = v;
			r = R8(TEMP_ROW + 2);
			R32(TEMP_DIVIDER) = r;
			if ((int32_t)R16(TEMP_ROW + 6) < (int32_t)r6)
				r = v;
			q = sdiv((int32_t)((r6 - w) * m), (int32_t)r);
			if (q < -13)
				q = -13;
			else if (q > 13)
				q = 13;
			v = (((uint32_t)q + 0x20) & 0x3F) | 0x40;
		} else
			v = 0x60;
		os_reg_write(a, v);
		if (R8(TEMP_FLAGS) & 2) {
			q = sdiv((int32_t)((r6 - R32(TEMP_REF)) * R32(TEMP_FACTOR)), (int32_t)R8(TEMP_ROW + 4));
			R16(SLOPE + 2 * i) = (uint16_t)((uint32_t)q << 4);
		} else
			R16(SLOPE + 2 * i) = 0;
	}
}

/* the window around the power table value T: k = os_rec_find_freq(word DEV + 0xE8, byte DEV + 0xE0, 0) (0xFF counted as 1),
 * T = the word PWRTAB + 16 k + 4 h, h the halfword IDXTAB + 2 * (word DEV + 0xEC).  The probe r6 goes to TRK + 0x30.  r7 is
 * 30.0f, except 15.0f when r6 - 0x190 is not below 0x74 (unsigned) and T - 0x190 is below it.  The bounds T + 1.13 r7 and
 * T - 1.13 r7 (soft float, then truncated to unsigned) are stored at TRK + 0x34 / + 0x38; r6 above the first or below the
 * second (unsigned) sets the busy word TRK + 0x3C, which os_rpc_call takes and clears again when the word STATIONS_READY is set. */
static void window(uint32_t r6)
{
	uint32_t k, t, r7, tv, up, lo;
	uint64_t d, e;

	k = os_rec_find_freq(R32(CUR_BAND), R8(CUR_CHANNEL), 0);
	if (k == 0xFF)
		k = 1;
	r7 = F30;
	R32(TEMP_LAST) = r6;
	if (r6 - 0x190 >= 0x74) {
		t = R32(TEMP_LEVELS + (k << 4) + 4 * R16(COL_INDEX + 2 * R32(CUR_WIDTH)));
		r7 = F15;
		if (t - 0x190 >= 0x74)
			r7 = F30;
	}
	t = R32(TEMP_LEVELS + (k << 4) + 4 * R16(COL_INDEX + 2 * R32(CUR_WIDTH)));
	tv = os_u2f(t);
	d = os_f2d(r7);
	e = os_dmul((uint32_t)d, (uint32_t)(d >> 32), 0x7739F341, 0x3FF21EBB);
	up = os_f2u(os_fadd(os_d2f((uint32_t)e, (uint32_t)(e >> 32)), tv));
	R32(TEMP_MAX) = up;
	e = os_dmul((uint32_t)d, (uint32_t)(d >> 32), 0x7739F341, 0xBFF21EBB);
	lo = os_f2u(os_fadd(os_d2f((uint32_t)e, (uint32_t)(e >> 32)), tv));
	R32(TEMP_MIN) = lo;
	if (r6 > up || r6 < lo) {
		R32(TEMP_CAL_ASKED) = 1;
		if (R32(STATIONS_READY) != 0) {
			os_rpc_call(AT_RETUNE, DEV_STATE);
			R32(TEMP_CAL_ASKED) = 0;
		}
	}
}

/* the cubic: the block of 4 floats b[0..3] from os_blk16_get (nothing when it returns 0); x = the float of r6;
 * p = b[0] x^3 + b[1] x^2 + b[2] x + b[3] (each term single-precision product chain x * b, then widened; the three sums in
 * double, b[3] added last), rounded by os_dround; r5 = (p + byte BUF32 + 0xF) & 0xFF.  When the word CAL_LOADED is set the
 * register 0x2D is first read (os_hw_xfer_byte) and the write is skipped when read - r5 + 9 is at most 18 (unsigned);
 * else os_hw_put(0x2D, r5).  Then, when TRK + 4 is 1 and the halfword DEV + 0xA is above 1: delay 2 and os_cal_all. */
static void cubic(uint32_t r6)
{
	uint32_t b[4], x, sl, r5, c;
	uint64_t e, t1, t2, t3, d;

	if (os_blk16_get((uint32_t)(uintptr_t)b) == 0)
		return;
	sl = R8(TEMP_BLOCK + 0xF);
	e = os_f2d(b[3]);
	x = os_i2f(r6);
	t1 = os_f2d(os_fmul(x, b[2]));
	t2 = os_f2d(os_fmul(os_fmul(x, b[1]), x));
	t3 = os_f2d(os_fmul(os_fmul(os_fmul(x, b[0]), x), x));
	d = os_dadd((uint32_t)t3, (uint32_t)(t3 >> 32), (uint32_t)t2, (uint32_t)(t2 >> 32));
	d = os_dadd((uint32_t)d, (uint32_t)(d >> 32), (uint32_t)t1, (uint32_t)(t1 >> 32));
	d = os_dadd((uint32_t)d, (uint32_t)(d >> 32), (uint32_t)e, (uint32_t)(e >> 32));
	r5 = (os_dround((uint32_t)d, (uint32_t)(d >> 32)) + sl) & 0xFF;
	if (R32(CAL_LOADED) != 0) {
		c = os_hw_xfer_byte(0x2D);
		if (c - r5 + 9 <= 0x12)
			return;
	}
	os_hw_put(0x2D, r5);
	if (R32(PHY_UP) == 1 && R16(CHIP_REVISION) > 1) {
		os_delay(2);
		os_cal_all();
	}
}

/* stock 0xBE5C (no argument, void; pushes r4-fp, lr): counts a tick (word TRK + 0x2C); when the start word TRK + 0x28 is set, the
 * probe base TRK + 8 = os_temp_base_read(), the start word cleared and a delay of 10.  r6 = os_temp_read() - base + 0x200
 * (32 bit, compared signed in the chains and unsigned in the window).  The 32 byte block is fetched (os_blk32_get into
 * BUF32), then chains(), then, when the halfword DEV + 0xA is above 1 (unsigned), the word CAL_USABLE is set, the busy word TRK + 0x3C
 * is clear and bit 2 of the flags byte TRK + 1 is set: window(); then, when bit 3 of the flags is set: cubic().  The flags byte is
 * reloaded at each test.  Stock quirks: the row pointer ROW is not advanced by the loop, the stack bytes prepared for
 * os_rec_find_freq (its third argument is 0) are dead stores. */
void os_temp_track(void)
{
	uint32_t r6;

	R32(COUNT_TEMP) = R32(COUNT_TEMP) + 1;
	if (R32(TEMP_BASE_STALE) != 0) {
		R32(TEMP_BASE) = os_temp_base_read();
		R32(TEMP_BASE_STALE) = 0;
		os_delay(10);
	}
	r6 = os_temp_read() - R32(TEMP_BASE) + 0x200;
	os_blk32_get(TEMP_BLOCK);
	chains(r6);
	if (R16(CHIP_REVISION) > 1 && R32(CAL_USABLE) != 0 && R32(TEMP_CAL_ASKED) == 0 && (R8(TEMP_FLAGS) & 4) != 0)
		window(r6);
	if (R8(TEMP_FLAGS) & 8)
		cubic(r6);
}

/* ------------------------------------------------------------------ 0x7CD0 */
/* stock 0x7CD0: the radio gain / switch register 0xA0004020 (byte wide: read only when the word IO_READ_ON is set, written
 * only when the word IO_WRITE_ON is set) and the register table RADIO_REGS of the record p.  The words WIDTH_5 /
 * +0x1C start at 0; the register loses bits 7 / 6.  When the word p + 0xE8 is set the state word p + 0xEC follows the
 * mode word p + 0xE0: 0xC9..0xD2 -> bit 7 and 6 set, +0x18 = 1, state 3; 0xD3..0xDB -> bit 7 cleared and 6 set, +0x1C = 1,
 * state 2; 0xDC..0xE2 -> both cleared, state 0; 7..0xB or 0xB7..0xBD when the state is 2 -> as 0xD3.. (state 2).  Then the
 * list (the pairs {index, value} of LIST_GAIN_5GHZ, or LIST_GAIN_2GHZ when +0xE8 is zero or unset after the machine, ended by {0xFF, 0xFF}) is
 * written into the table, then the list the callback p + 0x114 returns for p, the low 3 bits of the register 0xA0005604 take the
 * byte p + 0xF4 and, when the word p + 0xF8 is 0x30, 0xA00041C0 = 0x64.  A state 2 / 3 ends as 0.  Returns the state word read. */
uint32_t os_gain_setup(uint32_t p)
{
	const uint32_t reg = RADIO_REGS + 0x20, tab = RADIO_REGS;
	uint32_t e, w, v, x, y, a, b, s, tbl, list;

#define RD() (e ? (R32(reg) & 0xFF) : 0)
#define WR(val) do { if (w != 0) R32(reg) = (val); } while (0)
	R32(WIDTH_5) = 0;
	R32(WIDTH_10) = 0;
	e = R32(IO_READ_ON);
	x = RD();
	w = R32(IO_WRITE_ON);
	WR(x & ~0x80u);
	x = RD();
	WR(x & ~0x40u);
	if (R32(p + DEV_BAND) == 0) {
		tbl = LIST_GAIN_2GHZ;
		goto copy;
	}
	v = R32(p + DEV_CHANNEL);
	if (v - 0xC9 <= 9) {
		R32(WIDTH_5) = 1;
		x = RD() | 0x80;
		WR(x);
		y = RD() | 0x40;
		WR(y);
		R32(p + DEV_WIDTH) = 3;
	} else if (v - 0xD3 <= 8) {
		R32(WIDTH_10) = 1;
		x = RD() & ~0x80u;
		WR(x);
		y = RD() | 0x40;
		WR(y);
		R32(p + DEV_WIDTH) = 2;
	} else if (v - 0xDC <= 6) {
		x = RD() & ~0x80u;
		WR(x);
		y = RD() & ~0x40u;
		WR(y);
		R32(p + DEV_WIDTH) = 0;
	} else if ((v - 7 <= 4 || v - 0xB7 <= 6) && R32(p + DEV_WIDTH) == 2) {
		R32(WIDTH_10) = 1;
		x = RD() & ~0x80u;
		WR(x);
		y = RD() | 0x40;
		WR(y);
		R32(p + DEV_WIDTH) = 2;
	} else {
		tbl = LIST_GAIN_5GHZ;
		goto copy;
	}
	tbl = R32(p + DEV_BAND) == 0 ? LIST_GAIN_2GHZ : LIST_GAIN_5GHZ;
copy:
	if (w != 0) {
		for (;;) {
			a = R16(tbl);
			b = R16(tbl + 2);
			tbl += 4;
			if (a == 0xFF && b == 0xFF)
				break;
			R32(tab + (a << 2)) = b;
		}
	}
	list = ((uint32_t (*)(uint32_t))R32(p + 0x114))(p);
	if (list != 0 && R32(IO_WRITE_ON) != 0) {
		for (;;) {
			a = R16(list);
			b = R16(list + 2);
			list += 4;
			if (a == 0xFF && b == 0xFF)
				break;
			R32(tab + (a << 2)) = b;
		}
	}
	x = R32(IO_READ_ON) != 0 ? (R32(RADIO_REGS + 0x1604) & 0xFF) : 0;
	x = (x & ~7u) | (R8(p + DEV_PRIMARY_POS) & 7);
	s = R32(IO_WRITE_ON);
	if (s != 0)
		R32(RADIO_REGS + 0x1604) = x;
	if (R32(p + DEV_REGION) == 0x30 && s != 0)
		R32(RADIO_REGS + 0x1C0) = 0x64;
	s = R32(p + DEV_WIDTH);
	if (s == 2 || s == 3)
		R32(p + DEV_WIDTH) = 0;
	return s;
#undef RD
#undef WR
}

/* ------------------------------------------------------------------ 0x6504 */
/* stock 0x6504: the board, from the flash: its address (0xC and 0x10; 00:96:40:11:BE:EF without one), its kind (0x28EE, or else BOARD_FUSES), its region
 * (0x2928 and 0x292A, valid when bits 8..15 are 0x80)
 * and, when 0x2500 reads 0x8000, FLASH_C, FLASH_10, FLASH_TEMP_MODE and FLASH_LOCKED. Returns what the stock left in r0. */
uint32_t os_board_read(void)
{
	const uint32_t r4 = FLASH_STATE, r6 = BOARD_STATE, r5 = BOARD_KIND, r1 = BOARD_FUSES;
	uint32_t fb, x, r0, r2, r3, v, w;

	R32(FLASH_C) = 0x90;
	R32(FLASH_10) = 0x64;
	fb = R32(REG_NOTIFY) & 0x10000;
	x = os_flash_read_word(0xC);
	R32(FLASH_ADDR) = x;
	x = os_flash_read_word(0x10);
	R32(FLASH_ADDR_2) = x;
	x = R32(FLASH_ADDR);
	R32(r6) = x;
	R16(BOARD_ADDR_2) = R16(FLASH_ADDR_2);
	if (x == 0xFFFFFFFFu) {
		R32(r6) = 0x11409600;
		R16(BOARD_ADDR_2) = 0xEFBE;
	}
	r0 = os_flash_read_word(0x28EE);
	r2 = (r0 >> 8) & 0xFF;
	if (r2 != 0 && r2 != 0xFF) {
		R32(r5) = r2;
		R8(BOARD_FLASH_BITS) = (uint8_t)(r0 & 0xE0);
		R8(BOARD_FLASH_BIT_2) = (uint8_t)((r0 >> 2) & 1);
	} else {
		R8(BOARD_FLASH_BITS) = 0;
		R32(r5) = 0xFF;
		r0 = R32(r1);
		if (r0 != 0xFFFF) {
			r2 = r0 & 0x180;
			if (r2 == 0) {
				R32(r5) = 0x91;
			} else if (r2 == 0x100) {
				R32(r5) = 0x81;
			} else if (r2 == 0x180) {
				r0 &= 4;
				if (fb == 0)
					R32(r5) = r0 != 0 ? 0xA2 : 0xA1;
				else
					R32(r5) = r0 == 0 ? 0xA3 : 0xA4;
			}
		}
	}
	R32(BOARD_KIND_COPY) = R32(r5);
	R32(BOARD_FUSES_COPY) = R32(r1);
	r0 = os_flash_read_word(0x2928);
	if (((r0 >> 8) & 0xFF) != 0x80) {
		R16(BOARD_REGION) = 0xFF;
	} else {
		R16(BOARD_REGION) = (uint16_t)(r0 & 0xFF);
		r0 &= 0xFF;
		if (R8(BOARD_BAND) == 2 && (r0 == 1 || r0 == 3 || r0 == 4 || r0 == 5))
			R8(CFG_FLASH_2928) = 1;
		else
			R8(CFG_FLASH_2928) = 0;
	}
	r0 = os_flash_read_word(0x292A);
	if (((r0 >> 8) & 0xFF) != 0x80)
		R16(CFG_REGION_2) = 0;
	else
		R16(CFG_REGION_2) = (uint16_t)(r0 & 0xFF);
	r0 = os_flash_read_word(0x2900);
	R32(FLASH_2900) = (r0 >> 16) & 0xF;
	R32(FLASH_LOCKED) = 0;
	r0 = os_flash_read_word(0x2500) & 0xFFFF;
	if (r0 != 0x8000)
		return r0;
	r0 = os_flash_read_word(0x2505);
	r3 = r0 >> 24;
	v = r0 & 0xFF;
	R32(FLASH_10) = r3;
	R32(FLASH_C) = v;
	if (r3 == 0)
		R32(FLASH_10) = 0x64;
	w = R32(r5);
	if (w == 0x81 || w == 0x89 || w == 0x8A || w == 0x83 || w == 0x84 || w == 0x87 || w == 0x86) {
		R32(FLASH_C) = 0;
		if (w == 0x81) {
			r0 = os_flash_read_word(0x28F0);
			x = (r0 >> 24) | (((r0 >> 16) & 0xFF) << 8) | (((r0 >> 8) & 0xFF) << 16) | ((r0 & 0xFF) << 24);
			if (x < 0x63386164 && R8(BOARD_BAND) == 2)
				R32(r4) = 6;
		}
	} else if (v == 0 || v == 0xFF) {
		R32(FLASH_C) = 0x90;
	}
	r0 = os_flash_read_word(0x2509) & 0xFF;
	R32(FLASH_LOCKED) = r0;
	return r0;
}
uint32_t os_rx_enable(uint32_t x);
uint32_t os_zero4h(uint16_t *p);

/* stock 0xB7A4 (a = the radio state block, f = 0 / non zero; the stock pushes r4-fp, ip, lr: r12 is kept, r1-r3 change).  Returns 0 at once when the mode word
 * a[0xE8] is 1 and
 * the halfword a[0x1E] is 2, or the mode is 0 and the halfword is 1.  Else the counter COUNT_CMD_GAIN is bumped, and when f is 0 the interrupts are masked (CPSR |
 * 0xC0, the old
 * CPSR kept) and the ThreadX object GAIN_MUTEX is taken (ROM ROM_MUTEX_GET(object, -1)).  The register bit 3 of REG_RX_CTRL is cleared (0xD4806858), bit 2 of
 * REG_RADIO_CTRL raised, the
 * word REG_TIMER_ON (kept in fp) loses bit 0, bits 4 / 5 of 0x800082D4 are raised, then the status word REG_BUSY is polled for bit 18 to drop (at most 0x3E9 reads,
 * the stock
 * delay loop 0xD73C between two reads).  The state DEV_STATE is handled by 0x8B4C, the bits of 0x800082D4 and the word REG_TIMER_ON are restored and the register bit
 * 3 is set again.
 * The four 4-byte entries CHAIN_GAINS + 4 i are cleared and refilled by the table reader 0x12CFC(a[0xE8], DEV_STATE[0x138], entry, i), i = 0..3; their signed bytes +1 /
 * +5 / +9 / +0xD
 * (s0..s3) and +0 / +4 / +8 / +0xC (t0..t3) give the eight halfword gains x 8 at GAINS_RSSI (t) and GAINS_RSSI_2 (s) (the two blocks are cleared by 0xD480B430 first), and
 * the sum of s
 * (divided by 4, rounded to zero) feeds the word 0xA000415C (minus half of it, when the word IO_WRITE_ON is set) and the halfword RSSI_ON.  When f is 0 the CPSR
 * is restored and
 * the object given back (ROM ROM_MUTEX_PUT).  The counter +0x14 is bumped, returns 1. */
uint32_t os_gain_sync(uint32_t a, uint32_t f)
{
	const uint32_t obj = GAIN_MUTEX, st = DEV_STATE, gb = CHAIN_GAINS, ra = REG_RADIO_CTRL, rb = REG_TIMER_ON, tb = GAINS_RSSI, sb = GAINS_RSSI_2;
	uint32_t m = R32(a + DEV_BAND), n = 0x3E8, psr = 0, fp, v, i, s0, s1, s2, s3, t0, t1, t2, t3, sum, h, lr;

	if (m == 1) {
		if (R16(a + DEV_BANDS) == 2)
			return 0;
	} else if (m == 0) {
		if (R16(a + DEV_BANDS) == 1)
			return 0;
	}
	R32(COUNT_CMD_GAIN) = R32(COUNT_CMD_GAIN) + 1;
	if (f == 0) {
		psr = cpsr_read();
		cpsr_write_c(psr | 0xC0);
		(void)TX2(ROM_MUTEX_GET)(obj, 0xFFFFFFFFu);
	}
	(void)os_rx_enable(0);
	v = R32(ra);
	R32(ra) = v | 4;
	fp = R32(rb);
	v = R32(rb);
	R32(rb) = v & ~1u;
	v = R32(REG_CTRL);
	R32(REG_CTRL) = v | 0x30;
	for (;;) {
		if ((R32(rb + 0x294) & 0x40000) == 0)
			break;
		if (n-- == 0)
			break;
		os_spin();
	}
	(void)os_chan_setup(st);
	v = R32(REG_CTRL);
	R32(REG_CTRL) = v & ~0x30u;
	R32(rb) = fp;
	(void)os_rx_enable(1);
	R32(gb) = 0;
	R32(gb + 4) = 0;
	R32(gb + 8) = 0;
	R32(gb + 0xC) = 0;
	for (i = 0; i < 4; i++)
		(void)os_tab4_get(R32(CUR_BAND), R32(CUR_CHANNEL_SET), (uint8_t *)(uintptr_t)(gb + CGN_SIZE * i), i);
	(void)os_zero4h((uint16_t *)(uintptr_t)tb);
	(void)os_zero4h((uint16_t *)(uintptr_t)sb);
	s0 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(0));
	s1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(1));
	s2 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(2));
	s3 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(3));
	sum = s1 + s0 + s2 + s3;
	R16(RSSI_ON) = sum;
	if (sum != 0) {
		h = sum + (uint32_t)((int32_t)sum >> 31 & 3);
		h = (uint32_t)((int32_t)(h << 14) >> 16);
		fp = h + 1;
		R16(RSSI_ON) = h;
		lr = R32(IO_WRITE_ON);
		fp = (uint32_t)((int32_t)(fp + (fp >> 31)) >> 1);
		fp = 0 - fp;
		if (lr != 0)
			R32(RADIO_REGS + 0x15C) = fp;
		R16(RSSI_ON) = h << 3;
	}
	R16(sb) = s0 << 3;
	t0 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(0));
	R16(tb) = t0 << 3;
	R16(sb + 2) = s1 << 3;
	t1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(1));
	R16(tb + 2) = t1 << 3;
	R16(sb + 4) = s2 << 3;
	t2 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(2));
	R16(tb + 4) = t2 << 3;
	R16(sb + 6) = s3 << 3;
	t3 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(3));
	R16(tb + 6) = t3 << 3;
	if (f == 0) {
		cpsr_write_c(psr);
		(void)TX1(ROM_MUTEX_PUT)(obj);
	}
	R32(COUNT_CMD_GAIN_ENDED) = R32(COUNT_CMD_GAIN_ENDED) + 1;
	return 1;
}

