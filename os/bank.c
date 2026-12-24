/* bank.c - tables played into the registers of the RF and baseband banks */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"
#include "open_calls.h"

/* ------------------------------------------------------------------ 0x35F9C */
/* stock 0x35F9C: apply the request a: its byte +8 selects mode 1 (byte +9 nonzero: set bit 0 of the flag byte ATTENUATION_ON,
 * save the bank registers 0x77, 0x5B.. 0x5E, 0x2C9 and 0x326 with the level +9 into the table LIST_ATTENUATION and load it with
 * os_bank_load) or mode 2 (set bit 1, the levels +9 / +0xA into LIST_ATTENUATION_2 + 2 / + 6, load it, byte CFG_ATTENUATION);
 * a zero level clears the flag bit.  Returns what the stock leaves in r0. */
uint32_t os_attenuation_set(const uint8_t *a)
{
	uint32_t f = R8(ATTENUATION_ON), t = LIST_ATTENUATION, x, l;

	if (a[8] & 1) {
		if (a[9] == 0) {
			f &= ~1u;
			R8(ATTENUATION_ON) = (uint8_t)f;
			return f;
		}
		f |= 1;
		R8(ATTENUATION_ON) = (uint8_t)f;
		x = os_bank_read(0x77);
		R8(t + RVL_VALUE_OF(6)) = (uint8_t)(x & ~0x20u);
		x = os_bank_read(0x5B) & 0x80;
		R8(t + RVL_VALUE_OF(0)) = (uint8_t)x;
		x = os_bank_read(0x5C) & 0x80;
		R8(t + RVL_VALUE_OF(1)) = (uint8_t)x;
		x = os_bank_read(0x5D) & 0x80;
		R8(t + RVL_VALUE_OF(2)) = (uint8_t)x;
		x = os_bank_read(0x5E) & 0x80;
		R8(t + RVL_VALUE_OF(3)) = (uint8_t)x;
		l = R8(t + RVL_VALUE_OF(0)) | 0x80;
		R8(t + RVL_VALUE_OF(0)) = (uint8_t)l;
		l |= a[9] & 0x7F;
		R8(t + RVL_VALUE_OF(0)) = (uint8_t)l;
		R8(t + RVL_VALUE_OF(1)) = (uint8_t)(R8(t + RVL_VALUE_OF(1)) | (a[9] & 0x7F));
		R8(t + RVL_VALUE_OF(2)) = (uint8_t)(R8(t + RVL_VALUE_OF(2)) | (a[9] & 0x7F));
		R8(t + RVL_VALUE_OF(3)) = (uint8_t)(x | (a[9] & 0x7F));
		R8(t + RVL_VALUE_OF(4)) = 0;
		R8(t + RVL_VALUE_OF(5)) = 0;
		R8(t + RVL_VALUE_OF(8)) = (uint8_t)((os_bank_read(0x2C9) & 0xF8) | 4);
		R8(t + RVL_VALUE_OF(9)) = (uint8_t)(0u - a[9]);
		R8(t + RVL_VALUE_OF(10)) = (uint8_t)(0u - a[9]);
		R8(t + RVL_VALUE_OF(7)) = (uint8_t)((os_bank_read(0x326) & 0x3F) | 0xC0);
		return bank_load_ret((const uint16_t *)(uintptr_t)t);
	}
	if (a[8] & 2) {
		if (a[9] == 0) {
			f &= ~2u;
			R8(ATTENUATION_ON) = (uint8_t)f;
			return f;
		}
		R8(ATTENUATION_ON) = (uint8_t)(f | 2);
		R8(LIST_ATTENUATION_2 + RVL_VALUE_OF(0)) = a[9];
		R8(LIST_ATTENUATION_2 + RVL_VALUE_OF(1)) = a[0xA];
		os_bank_load((const uint16_t *)LIST_ATTENUATION_2);
		R8(CFG_ATTENUATION) = a[9];
		return a[9];
	}
	if (a[8] == 0)
		R8(ATTENUATION_ON) = 0;
	return f;
}

/* stock 0x1BF8: bit 5 of bank register 0xC8, stored (0 / 1) in the second word of the record p;
 * returns it. */
uint32_t os_cmd_bank_flag(uint32_t *p)
{
	uint32_t v = (os_bank_read(0xC8) >> 5) & 1;

	R32((uintptr_t)p + 4) = v;
	return v;
}

/* stock 0x2EF8: read-modify-write of the bank register n: (old & ~mask) | v.  Returns n (the stock
 * leaves its first argument in r0 across the tail call). */
uint32_t os_bank_rmw(uint32_t n, uint32_t mask, uint32_t v)
{
	uint32_t x = os_bank_read(n);

	os_bank_write(n, (x & ~mask) | v);
	return n;
}

/* stock 0x18BF8: unless the flag word CAL_SCAN_DONE is zero, program the bank registers 0x710 and
 * 0x740..0x747 from the 16-byte rows of the two tables at CAL_SCAN_LOW / CAL_SCAN_HIGH selected by the
 * halfword index table at COL_INDEX: row a = p[+0xE8], column index h = halfword[b = p[+0xEC]];
 * register 0x740 + 2k (+1) takes byte k of the 4-byte cell of table 0 (1) of row a.  Returns 0 when
 * the flag word is zero, else 0x747 (what the stock tail call leaves in r0). */
uint32_t os_bank_prog(const uint32_t *p)
{
	const uint32_t idx = COL_INDEX, t0 = idx + 0x90, t1 = t0 + 0x20;
	uint32_t a, b, h;

	if (R32(CAL_SCAN_DONE) == 0)
		return 0;
	os_bank_write(0x710, 2);
	a = R32((uintptr_t)p + DEV_BAND);
	b = R32((uintptr_t)p + DEV_WIDTH);
	h = R16(idx + 2 * b);
	os_bank_write(0x740, R8(t0 + 16 * a + h * 4));
	a = R32((uintptr_t)p + DEV_BAND);
	b = R32((uintptr_t)p + DEV_WIDTH);
	h = R16(idx + 2 * b);
	os_bank_write(0x741, R8(t1 + 16 * a + h * 4));
	a = R32((uintptr_t)p + DEV_BAND);
	b = R32((uintptr_t)p + DEV_WIDTH);
	h = R16(idx + 2 * b);
	os_bank_write(0x742, R8(t0 + 16 * a + h * 4 + 1));
	a = R32((uintptr_t)p + DEV_BAND);
	b = R32((uintptr_t)p + DEV_WIDTH);
	h = R16(idx + 2 * b);
	os_bank_write(0x743, R8(t1 + 16 * a + h * 4 + 1));
	b = R32((uintptr_t)p + DEV_WIDTH);
	a = R32((uintptr_t)p + DEV_BAND);
	h = R16(idx + 2 * b);
	os_bank_write(0x744, R8(t0 + 16 * a + h * 4 + 2));
	b = R32((uintptr_t)p + DEV_WIDTH);
	a = R32((uintptr_t)p + DEV_BAND);
	h = R16(idx + 2 * b);
	os_bank_write(0x745, R8(t1 + 16 * a + h * 4 + 2));
	b = R32((uintptr_t)p + DEV_WIDTH);
	a = R32((uintptr_t)p + DEV_BAND);
	h = R16(idx + 2 * b);
	os_bank_write(0x746, R8(t0 + 16 * a + h * 4 + 3));
	b = R32((uintptr_t)p + DEV_WIDTH);
	a = R32((uintptr_t)p + DEV_BAND);
	h = R16(idx + 2 * b);
	os_bank_write(0x747, R8(t1 + 16 * a + h * 4 + 3));
	return 0x747;
}

/* stock 0x3B854, 0x3BC0C: the interface n says that it can make radio measurements (bit 4), that it manages the spectrum (bit 0): APB_CAPABILITY_1; its
 * beacon is to be made again.
 * Return what os_irq_mask_a_set gives. */
uint32_t os_radio_measure_on(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n);

	R8(b + APB_CAPABILITY_1) = R8(b + APB_CAPABILITY_1) | 0x10;
	R32(BCN_CHANGED + 4 * n) = b;
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

uint32_t os_spectrum_mgmt_on(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n);

	R8(b + APB_CAPABILITY_1) = R8(b + APB_CAPABILITY_1) | 0x1;
	R32(BCN_CHANGED + 4 * n) = b;
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* stock 0x43DE0: when the bit count of a is lower than that of b (counts taken modulo 256) the
 * result is a & 0xFF, otherwise b. */
uint32_t os_pick(uint32_t a, uint32_t b)
{
	uint32_t pa = os_popcount(a) & 0xFF;
	uint32_t pb = os_popcount(b) & 0xFF;

	return pa < pb ? (a & 0xFF) : b;
}

/* stock 0x13D0C: the fixed bank register setup of one radio mode: read-modify-write of 0x137, 0x802, 0x179, 0x51, 0x764, 0x120,
 * 0x153, 0x2D9, 0x204, 0xDD (twice), 0x5A, 0x28F, 0x80, 0x3B5, 0x3B6, 0x2D, 0x2E and plain writes of 0x7F, 0x632, 0xFB, 0x45,
 * 0x3CC, 0x3CD, 0x652 (0x580 is read and dropped).  Returns 0. */
uint32_t os_bank_setup(void)
{
	bank_rmw(0x137, 0xFE, 4);
	os_bank_write(0x7F, 0xFF);
	bank_rmw(0x137, 0xFB, 0);
	os_bank_read(0x580);
	os_bank_write(0x632, 0x7E);
	bank_rmw(0x802, 0xF8, 6);
	os_bank_write(0xFB, 2);
	bank_rmw(0x179, 0x1F, 0xE0);
	bank_rmw(0x51, 0x1F, 0x60);
	os_bank_write(0x45, 3);
	bank_rmw(0x764, 0xC0, 0xC);
	bank_rmw(0x120, 3, 0x38);
	bank_rmw(0x153, 3, 0x38);
	bank_rmw(0x2D9, 0xFFFFFFFFu, 0x80);
	bank_rmw(0x204, 0x7F, 0);
	bank_rmw(0xDD, 0xFD, 0);
	bank_rmw(0xDD, 0xFFFFFFFFu, 2);
	bank_rmw(0x5A, 0xFFFFFFFFu, 0x80);
	bank_rmw(0x28F, 0x7F, 0);
	bank_rmw(0x80, 0xFFFFFFFFu, 0x80);
	bank_rmw(0x3B5, 0xF6, 0);
	bank_rmw(0x3B6, 0xCF, 0);
	os_bank_write(0x3CC, 0);
	os_bank_write(0x3CD, 0);
	bank_rmw(0x2D, 0x1F, 0xC0);
	bank_rmw(0x2E, 0xFFFFFFFFu, 0x10);
	os_bank_write(0x652, 0x80);
	return 0;
}

/* ---- the table set-up 0xE44C */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xE4F4, 12 B: name given by os_tab_init_regs */
const char s_dma_mutex_e4f4[12] NAMED(0xE4F4) = "dma mutex";


/* stock 0xE44C (no argument; r1-r3, r12 scratch): a block of 0x70 bytes at REG_COPY_START is written in 16 words, in the stock order: the words +0 / +4 / +8 / +0xC
 * (first group), +0x50 / 0x54 / 0x58 / 0x5C (second) and +0x60 / 0x64 / 0x68 / 0x6C (third) are cleared, the words +0x40 / 0x44 / 0x48 / 0x4C set to 1;
 * the mutex COPY_MUTEX (name at 0xE4F4, priority inherit 1, 0x34 bytes) is created and the result of the ROM is returned. */
uint32_t os_tab_init_regs(void)
{
	R32(REG_COPY_START) = 0;
	R32(REG_COPY_MODE) = 1;
	R32(REG_COPY_DONE) = 0;
	R32(REG_COPY_START + 0x50) = 0;
	R32(REG_COPY_START + 0x04) = 0;
	R32(REG_COPY_MODE + 0x4) = 1;
	R32(REG_COPY_DONE + 0x4) = 0;
	R32(REG_COPY_START + 0x54) = 0;
	R32(REG_COPY_START + 0x08) = 0;
	R32(REG_COPY_MODE + 0x8) = 1;
	R32(REG_COPY_DONE + 0x8) = 0;
	R32(REG_COPY_START + 0x58) = 0;
	R32(REG_COPY_START + 0x0C) = 0;
	R32(REG_COPY_MODE + 0xC) = 1;
	R32(REG_COPY_DONE + 0xC) = 0;
	R32(REG_COPY_START + 0x5C) = 0;
	return ROM_TX(ROM_MUTEX_CREATE, g4_t)(COPY_MUTEX, 0xE4F4, 1, 0x34);
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x46780, 8 B: bank registers given d[1], reader 0x12B14 */
const uint16_t bank_regs_e1_46780[4] NAMED(0x46780) = {
	0x0682, 0x0692, 0x06B1, 0x06C1
};

/* 0x46788, 8 B: bank registers given d[0], reader 0x12B14 */
const uint16_t bank_regs_e0_46788[4] NAMED(0x46788) = {
	0x068A, 0x069A, 0x06B9, 0x06C9
};

/* 0x46790, 8 B: bank registers given d[1], reader 0x12A5C */
const uint16_t bank_regs_e1_46790[4] NAMED(0x46790) = {
	0x0806, 0x0812, 0x081E, 0x082A
};

/* 0x46798, 8 B: bank registers given d[0], reader 0x12A5C */
const uint16_t bank_regs_e0_46798[4] NAMED(0x46798) = {
	0x0809, 0x0815, 0x0821, 0x082D
};

/* 0x467A0, 8 B: bank registers given d[1], reader 0x12BCC */
const uint16_t bank_regs_e1_467a0[4] NAMED(0x467A0) = {
	0x080C, 0x0818, 0x0824, 0x0830
};

/* 0x467A8, 8 B: bank registers given d[0], reader 0x12BCC */
const uint16_t bank_regs_e0_467a8[4] NAMED(0x467A8) = {
	0x080F, 0x081B, 0x0827, 0x0833
};

/* 0x469B8, 8 B: bank registers given the byte CAL_PAIRS_A + 48 ka + 12 s + 4 n + m */
const uint16_t bank_regs_lo_469b8[4] NAMED(0x469B8) = {
	0x080C, 0x0818, 0x0824, 0x0830
};

/* 0x469C0, 8 B: bank registers given the byte CAL_PAIRS_A_2 + ... */
const uint16_t bank_regs_hi_469c0[4] NAMED(0x469C0) = {
	0x080F, 0x081B, 0x0827, 0x0833
};

/* the key words of 0xE678 / 0xE7E0 from the record p: a = byte 0 / byte 1 of the word +0xE8 go to the bytes 2 / 3 (the two low bytes are stack
 * garbage in the stock, never read by the table readers), b = bytes 2 / 3 of the word +0xE8, the byte +0xE0 and (0xE678) the byte +0xEC */
static inline __attribute__((always_inline)) uint32_t key_a(uint32_t w)
{
	return ((w & 0xFF) << 16) | (((w >> 8) & 0xFF) << 24);
}

static inline __attribute__((always_inline)) uint32_t key_b(uint32_t w, uint32_t b2, uint32_t b3)
{
	return ((w >> 16) & 0xFF) | ((w >> 24) << 8) | (b2 << 16) | (b3 << 24);
}

/* ------------------------------------------------------------------ 0xE678 */
/* stock 0xE678 (record p): bank registers from the two table readers.  The key words come from the word +0xE8 and the bytes +0xE0 / +0xEC of p.  For
 * e = 0..2, n = 0..3 the reader 0x12A5C(a, b, d, n, e) fills two bytes d: the bank register (the halfword BANKS_CAL47_HIGH + 2 n) - e gets d[1] and the bank
 * register (the halfword BANKS_CAL47_LOW + 2 n) - e gets d[0] (both 0 when the reader fails); then for e = 0..1 the same with 0x12B14 and the tables
 * BANKS_CAL48_HIGH / BANKS_CAL48_LOW.  Returns nothing. */
void os_bank_regs_single(const uint8_t *p)
{
	uint8_t d[2];
	uint32_t w = R32((uintptr_t)p + DEV_BAND), a = key_a(w), b = key_b(w, p[0xE0], p[0xEC]), n, e;

	for (e = 0; e < 3; e++) {
		for (n = 0; n < 4; n++) {
			if (os_tab2_get_a(a, b, d, n, e) != 0) {
				os_bank_write(R16(BANKS_CAL47_HIGH + 2 * n) - e, d[1]);
				os_bank_write(R16(BANKS_CAL47_LOW + 2 * n) - e, d[0]);
			} else {
				os_bank_write(R16(BANKS_CAL47_HIGH + 2 * n) - e, 0);
				os_bank_write(R16(BANKS_CAL47_LOW + 2 * n) - e, 0);
			}
		}
	}
	for (e = 0; e < 2; e++) {
		for (n = 0; n < 4; n++) {
			if (os_tab2_get_b(a, b, d, n, e) != 0) {
				os_bank_write(R16(BANKS_CAL48_HIGH + 2 * n) - e, d[1]);
				os_bank_write(R16(BANKS_CAL48_LOW + 2 * n) - e, d[0]);
			} else {
				os_bank_write(R16(BANKS_CAL48_HIGH + 2 * n) - e, 0);
				os_bank_write(R16(BANKS_CAL48_LOW + 2 * n) - e, 0);
			}
		}
	}
}

/* ------------------------------------------------------------------ 0xE7E0 */
/* stock 0xE7E0 (record p): like os_bank_regs_single with the reader 0x12BCC (two byte pairs d and f), e = 0..2, n = 0..3 and the tables BANKS_CAL45_HIGH /
 * BANKS_CAL45_LOW: the bank
 * register (the halfword BANKS_CAL45_HIGH + 2 n) - e gets d[1] and the bank register (the halfword BANKS_CAL45_LOW + 2 n) - e gets d[0] (0 when the reader fails);
 * when e = 1 and
 * the reader succeeded, the registers 0x209B and 0x209C + (n << 8) + 0x100 get f[1] | 0x80 and f[0] | 0x80 through os_reg_write.  Returns nothing. */
void os_bank_regs_pair(const uint8_t *p)
{
	uint8_t d[2], f[2];
	uint32_t w = R32((uintptr_t)p + DEV_BAND), a = key_a(w), b = key_b(w, p[0xE0], 0), n, e, r;

	for (e = 0; e < 3; e++) {
		for (n = 0; n < 4; n++) {
			if (os_tab2_get_pair(a, b, d, f, n, e) != 0) {
				os_bank_write(R16(BANKS_CAL45_HIGH + 2 * n) - e, d[1]);
				os_bank_write(R16(BANKS_CAL45_LOW + 2 * n) - e, d[0]);
				if (e == 1) {
					r = (n << 8) + 0x100;
					os_reg_write(r | 0x209B, f[1] | 0x80);
					os_reg_write(r | 0x209C, f[0] | 0x80);
				}
			} else {
				os_bank_write(R16(BANKS_CAL45_HIGH + 2 * n) - e, 0);
				os_bank_write(R16(BANKS_CAL45_LOW + 2 * n) - e, 0);
			}
		}
	}
}

/* ------------------------------------------------------------------ 0x14E8C */
/* stock 0x14E8C (record p): when the word CAL_USABLE is set, the key words come from the word +0xE8 and the byte +0xE0 of p; the stock service 0x440F8(w, byte +0xE0, n)
 * gives the row set ka (0xFF becomes 1) once for n = 0 (tables CAL_PAIRS_A / CAL_PAIRS_A_2, 48 bytes per set); for n = 0..2, m = 0..3 the bank register
 * (the halfword BANKS_PAIRS_A + 2 m) - n gets the byte at CAL_PAIRS_A + 48 ka + 12 s + 4 n + m and (BANKS_PAIRS_A_2 + 2 m) - n the byte at CAL_PAIRS_A_2 + 48 ka +
 * 12 s + 4 n + m
 * (s = the halfword COL_INDEX + 2 * the word +0xEC); the service is called again (kb) and the registers ((m << 8) + 0x100) | 0x2000 | the byte PHY_CAL + n and
 * | the byte CAL_LEVELS_REGS_2 + n get the bytes of the tables CAL_LEVELS_1 and CAL_LEVELS_2 (64 kb + 48 s + 16 n + 4 m), then the bits 0x80 of the registers
 * 0x209B and 0x209C |
 * ((m << 8) + 0x100) are cleared (os_reg_bic).  Returns nothing. */
void os_bank_tab_service(const uint8_t *p)
{
	uint32_t w, ka, kb, s, n, m, hi, rg;

	if (R32(PHY_CAL + 0x14) == 0)
		return;
	w = R32((uintptr_t)p + DEV_BAND);
	ka = os_rec_find_freq(w, p[0xE0], 0);
	if (ka == 0xFF)
		ka = 1;
	for (n = 0; n < 3; n++) {
		for (m = 0; m < 4; m++) {
			s = R16(COL_INDEX + 2 * R32((uintptr_t)p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PAIRS_A + 2 * m) - n, R8(CAL_PAIRS_A + 48 * ka + 12 * s + 4 * n + m));
			s = R16(COL_INDEX + 2 * R32((uintptr_t)p + DEV_WIDTH));
			os_bank_write(R16(BANKS_PAIRS_A_2 + 2 * m) - n, R8(CAL_PAIRS_A + 0x150 + 48 * ka + 12 * s + 4 * n + m));
			w = R32((uintptr_t)p + DEV_BAND);
			kb = os_rec_find_freq(w, p[0xE0], 0);
			if (kb == 0xFF)
				kb = 1;
			hi = (m << 8) + 0x100;
			rg = hi | 0x2000;
			s = R16(COL_INDEX + 2 * R32((uintptr_t)p + DEV_WIDTH));
			os_reg_write(rg | R8(PHY_CAL + n), R8(CAL_LEVELS_1 + 192 * kb + 48 * s + 16 * n + 4 * m));
			s = R16(COL_INDEX + 2 * R32((uintptr_t)p + DEV_WIDTH));
			os_reg_write(rg | R8(CAL_LEVELS_REGS_2 + n), R8(CAL_LEVELS_2 + 192 * kb + 48 * s + 16 * n + 4 * m));
			os_reg_bic(0x209B | hi, 0x80);
			os_reg_bic(0x209C | hi, 0x80);
		}
	}
}

/* ------------------------------------------------------------------ 0x43A5C */
/* stock 0x43A5C (station a, b = 0 when it listens with one chain to save power): its two records of the rate control are set up again (os_rate_record_init): its
 * rates and the one it starts with. The first time ever, the tables of
 * RATE_GOODPUT_ are filled. Then, if the station is there, the first rate of each of its two lists bounds the MPDUs of its queues (os_queues_limit); without
 * a steering matrix (STN_STEERING 0xFF) the beamforming bit of
 * the rate word goes. */
uint32_t os_rate_station_reset(uint32_t a, uint32_t b)
{
	uint32_t m = a * 0x133, base, q, k, d, r, w;

	R32(R32(RATE_RECORDS) + (m << 2) + 2 * RCT_SIZE) = 0;	/* the word after the two records */
	if (R32(RATE_STARTED) == 0) {
		R32(RATE_STARTED) = 1;
		os_rate_goodput_init();
	}
	if (b != 0) {
		os_sta_one_stream_set(a, 0);
		base = R32(RATE_RECORDS) + (m << 2);
		os_rate_record_init(base, a, 1, 0);
		base = R32(RATE_RECORDS) + (m << 2);
		os_rate_record_init(base + RCT_SIZE, a, 1, 1);
	} else {
		os_sta_one_stream_set(a, 1);
		base = R32(RATE_RECORDS) + (m << 2);
		os_rate_record_init(base, a, 0, 0);
		base = R32(RATE_RECORDS) + (m << 2);
		os_rate_record_init(base + RCT_SIZE, a, 0, 1);
	}
	r = STA(a);
	q = R32(r + ASSOC_STA);
	if (q == 0)
		return r;
	for (k = 0; k < 2; k++) {
		base = R32(RATE_RECORDS) + (m << 2);
		if (k == 0)
			d = R32(RATE_LISTS) + (R32(base + RCT_STATION) << 7);
		else
			d = R32(RATE_LISTS) + (R32(base + RCT_SIZE + RCT_STATION) << 7) + 8 * RCE_SIZE;
		w = R32(d + RCE_WORD);
		if (R8(q + STN_STEERING) == 0xFF)
			w &= ~0x800000u;
		r = os_queues_limit(q, os_rate_entry(w), k, R8(d + RCE_NUMBER));
	}
	return r;
}

/* ------------------------------------------------------------------ 0x3F378 */
/* the 32-bit word at the slot of the request word w: the field 0x3F0000 becomes c, the field 0xF000000 is cleared and (a second store) b3 << 24 is or-ed in */
static inline __attribute__((always_inline)) void slot_upd(uint32_t w, uint32_t c, uint32_t b3)
{
	uint32_t p = os_rate_entry(w), v = R32(p + RTE_WORD);

	v = (v & ~0x3F0000u) | (c << 16);
	v &= ~0xF000000u;
	R32(p + RTE_WORD) = v;
	v |= b3 << 24;
	R32(p + RTE_WORD) = v;
}

/* stock 0x3F378 (table t of n entries of 4 bytes b0..b3): per entry the request word w is built from b0 (bits 0-2, 4-5 and bit 3 moved to bit 23) and b1 (the low 6 bits to
 * 8..13 when b0 & 3 < 2, else the low nibble to 8..11 and bits 6-7 to 12-13); os_code_map_status(b0 & 3, b1 & 0x3F, the signed b2, one of the bytes 0 / 1 / 4 / 5 picked
 * by bits 4-5 of b0, &c) gives the code c (0x1A when it fails); when c is 0x1B..0x1F the halfword CODE_TABLE + 2 c becomes the signed b2 and the callback in the word
 * HOOK_BANK runs (argument DEV_STATE); then the slots of w (and, when b0 & 3 is not 0, of w + 0x40, w + 0x400040 and w + 0x400000; else, when b1 & 0x3F < 5, of
 * w + 0x8000) get c and b3 (slot_upd).  At the end os_answer_rates_read() is the result. */
uint32_t os_power_codes_set(const uint8_t *t, uint32_t n)
{
	uint32_t i, w, b0, b1, c, b3, hi;
	uint8_t o = 0;

	for (i = 0; i < n; i++) {
		const uint8_t *e = t + 4 * i;

		b0 = e[0];
		b1 = e[1];
		b3 = e[3];
		hi = (b0 & 0x37) | (((b0 >> 3) & 1) << 23);
		if ((b0 & 3) < 2)
			w = hi | ((b1 & 0x3F) << 8);
		else
			w = ((b1 & 0xF) << 8) | ((b1 >> 6) << 12) | hi;
		if (os_code_map_status(b0 & 3, b1 & 0x3F, (uint32_t)(int32_t)(int8_t)e[2], (0x05040100u >> (8 * ((b0 >> 4) & 3))) & 0xFF, &o) != 0)
			o = 0x1A;
		c = o;
		if (c - 0x1B <= 4) {
			R16(CODE_TABLE + 2 * c) = (uint16_t)(int16_t)(int8_t)e[2];
			STOCK(R32(HOOK_BANK), g1_t)(DEV_STATE);
		}
		slot_upd(w, c, b3);
		if ((e[0] & 3) != 0) {
			slot_upd(w + 0x40, c, b3);
			w += 0x400040;
			slot_upd(w, c, b3);
			slot_upd(w - 0x40, c, b3);
		} else if ((e[1] & 0x3F) < 5) {
			slot_upd(w + 0x8000, c, b3);
		}
	}
	return os_answer_rates_read();
}
