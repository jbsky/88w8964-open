/* cal_iq.c - radio calibration: I/Q and phase offsets */
#include "map.h"
#include "firmware.h"

/* ---- the radio calibration scans 0x148A8 and 0x14050 and their driver 0x14D40 */

uint32_t os_reg_or(uint32_t a, uint32_t b);
uint32_t os_reg_bic(uint32_t a, uint32_t b);
uint32_t os_reg_mode(const uint8_t *p, uint32_t q, uint32_t m);
void os_bank_or(uint32_t n, uint32_t v);
void os_bank_write(uint32_t n, uint32_t v);


#define SCAN_A_RES     0x6EE94  /* 100 bytes per channel: the hit counts of 0x148A8 */
#define SCAN_A_FLAGS   0x6EE24  /* [16 record + 4 column + channel]: result flags of 0x148A8 */
#define SCAN_B_RES     0x6F0A4  /* the same for 0x14050 */
#define SCAN_B_FLAGS   0x6F034

#define FLAG_NO_EDGE   1        /* 100 counts without an edge */
#define FLAG_UNDECIDED 2        /* 0x14050 only: five rounds of 16 counts without a verdict */
#define FLAG_TRIES     4        /* five rounds without an edge */
#define FLAG_FINAL     8        /* the final count: high for 0x148A8, low for 0x14050 */

#define SAMPLES        16       /* readings of the status register per count */
#define HIGH           8        /* a count of at least HIGH is a high level */
#define ROUNDS         5
#define MAXCOUNTS      100

/* Per channel ch: 0x4113 + 0x100 ch is the control register (the mode sits in bits 3..4 for 0x148A8, bits 0..1 for 0x14050), 0x4102 + 0x100 ch the status read back. */
static inline uint32_t ctl_reg(uint32_t ch)
{
	return (0x100 + (ch << 8)) | 0x4013;
}

static inline uint32_t stat_reg(uint32_t ch)
{
	return (0x100 + (ch << 8)) | 0x4002;
}

/* The number of the 16 readings of the register r (a delay of 1 after each) that have a bit of `bit` set. */
static uint32_t count_hits(uint32_t r, uint32_t bit)
{
	uint32_t i, n = 0;

	for (i = 0; i < SAMPLES; i++) {
		if (os_reg_read(r) & bit)
			n++;
		os_delay(1);
	}
	return n;
}

/* Sets the result flag f of the record tab for the channel ch, in the column the mode of the context ctx selects.  ch is the second argument: the stock leaves it in r1. */
static void set_flag(uint32_t ctx, uint32_t ch, uint32_t tab, uint32_t f)
{
	R8(tab + 4 * R16(COL_INDEX + 2 * R32(ctx + DEV_WIDTH)) + ch) |= f;
}

/* One step of the mode of the control register w: step m of a Gray-coded cycle (gray, 0x148A8: bits 3..4 go 00 01 11 10) or the mode m & 3 of os_reg_mode. */
static void mode_step(uint32_t ctx, uint32_t w, uint32_t m, uint32_t gray)
{
	if (!gray) {
		os_reg_mode((const uint8_t *)(uintptr_t)ctx, w, m & 3);
		return;
	}
	switch (m & 3) {
	case 0:
		os_reg_bic(w, 0x18);
		break;
	case 1:
		os_reg_or(w, 8);
		break;
	case 2:
		os_reg_or(w, 0x10);
		break;
	default:
		os_reg_bic(w, 8);
		break;
	}
}

/* One round of the edge search: counts into res[0], res[1], ... (one mode step and a delay before each but the first) until a count is high while the two before it
 * were not both on the same side of HIGH, at most MAXCOUNTS of them.  *m is the running step counter.  Returns the index of that count, MAXCOUNTS when there is none. */
static uint32_t edge_round(uint32_t ctx, uint32_t ch, uint32_t res, uint32_t bit, uint32_t gray, uint32_t *m)
{
	uint32_t n, c;

	R8(res) = count_hits(stat_reg(ch), bit);
	for (n = 1; n < MAXCOUNTS; n++) {
		(*m)++;
		mode_step(ctx, ctl_reg(ch), *m, gray);
		os_delay(1);
		c = count_hits(stat_reg(ch), bit);
		R8(res + n) = c;
		if (n >= 2 && c >= HIGH && (R8(res + n - 1) >= HIGH) != (R8(res + n - 2) >= HIGH))
			return n;
	}
	return MAXCOUNTS;
}

/* Up to ROUNDS edge searches, until one finds an edge.  Flags FLAG_NO_EDGE for every round that does not, FLAG_TRIES when none does. */
static void edge_rounds(uint32_t ctx, uint32_t ch, uint32_t res, uint32_t tab, uint32_t bit, uint32_t gray, uint32_t *m)
{
	uint32_t k = 0;

	do {
		uint32_t n = edge_round(ctx, ch, res, bit, gray, m);

		if (n == MAXCOUNTS)
			set_flag(ctx, ch, tab, FLAG_NO_EDGE);
		else
			break;
		k++;
	} while (k < ROUNDS);
	if (k == ROUNDS)
		set_flag(ctx, ch, tab, FLAG_TRIES);
}

/* Gray-code order of the mode of 0x148A8, and of 0x14050 from the generation 3 on: the first mode of a register whose two bits read m (0 1 2 3 -> 0 1 3 2). */
static inline uint32_t gray_mode(uint32_t m)
{
	return m == 2 ? 3 : m == 3 ? 2 : m;
}

/* stock 0x148A8: calibration scan of the channel ch of the context ctx (no result: every caller drops r0).  The record of the key (word +0xE8, byte +0xE0; 1 when
 * there is none) selects the flag row; the 100 count bytes at 0x6EE94 + 100 ch are cleared; the mode of the control register is read (bits 3..4, Gray-coded) and the edge
 * rounds count the status bit 0 while the mode is stepped.  Three more steps and a last count end it: a high one sets FLAG_FINAL. */
void os_cal_probe_scan(uint32_t ctx, uint32_t ch)
{
	uint32_t rec, res, tab, m, i;

	rec = os_rec_find_freq(R32(ctx + DEV_BAND), R8(ctx + DEV_CHANNEL), 0);
	if (rec == 0xFF)
		rec = 1;
	res = SCAN_A_RES + 100 * ch;
	os_memset_lib((uint8_t *)(uintptr_t)res, MAXCOUNTS, 0);
	m = gray_mode((os_reg_read(ctl_reg(ch)) >> 3) & 3);
	tab = SCAN_A_FLAGS + (rec << 4);
	edge_rounds(ctx, ch, res, tab, 1, 1, &m);
	for (i = 0; i < 3; i++) {
		m++;
		mode_step(ctx, ctl_reg(ch), m, 1);
		os_delay(1);
	}
	if (count_hits(stat_reg(ch), 1) >= HIGH)
		set_flag(ctx, ch, tab, FLAG_FINAL);
}

/* stock 0x14050: the scan 0x148A8 with the control bits 0..1 (mode_step through os_reg_mode) and the status bit 4 (no result either).  The bank 0x8BA bit 7 `hi`
 * and the mode ec of the context split it:
 *  - ec = 5 and hi: five rounds of 16 counts (res[0..15], one mode step before each but the first); the first four counts, high or not, give a 4-bit pattern whose verdict
 *    (verdict[]) is the number k of final steps, or none (next round; FLAG_UNDECIDED after the fifth);
 *  - else: k = 160 / (20, 40, 10, 5, 80, 160 for ec = 0..5, 20 above) by the ROM division, doubled for ec = 4 and 5 when not hi, then the edge rounds.
 * The k final steps follow; at the step k - 2 (not when ec = 5 and hi) a count follows, a low one sets FLAG_FINAL. */
void os_cal_probe_mode(uint32_t ctx, uint32_t ch)
{
	static const int8_t verdict[16] = {-1, 1, 2, 2, 3, -1, 3, 2, 0, 1, -1, 1, 0, 0, 3, -1};
	static const uint8_t divisor[6] = {0x14, 0x28, 0x0A, 0x05, 0x50, 0xA0};
	uint32_t hi, rec, res, tab, m, ec, k, n, i;

	hi = os_bank_read(0x8BA) >> 7;
	rec = os_rec_find_freq(R32(ctx + DEV_BAND), R8(ctx + DEV_CHANNEL), 0);
	if (rec == 0xFF)
		rec = 1;
	res = SCAN_B_RES + 100 * ch;
	os_memset_lib((uint8_t *)(uintptr_t)res, MAXCOUNTS, 0);
	m = os_reg_read(ctl_reg(ch)) & 3;
	if (R16(ctx + DEV_REVISION) >= 3)
		m = gray_mode(m);
	tab = SCAN_B_FLAGS + (rec << 4);
	ec = R32(ctx + DEV_WIDTH);
	k = 0;
	if (ec == 5 && hi != 0) {
		n = 0;
		do {
			uint32_t c = count_hits(stat_reg(ch), 0x10), f = c >= HIGH;

			R8(res) = c;
			for (i = 1; i < 16; i++) {
				m++;
				mode_step(ctx, ctl_reg(ch), m, 0);
				os_delay(1);
				c = count_hits(stat_reg(ch), 0x10);
				R8(res + i) = c;
				if (i < 4)
					f |= (c >= HIGH) << i;
			}
			n++;
			if (verdict[f] >= 0) {
				k = verdict[f];
				break;
			}
		} while (n < ROUNDS);
		if (n == ROUNDS)
			set_flag(ctx, ch, tab, FLAG_UNDECIDED);
	} else {
		k = ROM_UDIV(0xA0, ec < 6 ? divisor[ec] : 0x14);
		if ((ec == 5 || ec == 4) && hi == 0)
			k = (k << 25) >> 24;
		edge_rounds(ctx, ch, res, tab, 0x10, 0, &m);
	}
	for (i = 0; i < k; i++) {
		m++;
		mode_step(ctx, ctl_reg(ch), m, 0);
		os_delay(1);
		if (R32(ctx + DEV_WIDTH) == 5 && hi != 0)
			continue;
		if (i == k - 2 && count_hits(stat_reg(ch), 0x10) < HIGH)
			set_flag(ctx, ch, tab, FLAG_FINAL);
	}
}

/* stock 0x14D40: the calibration of every channel when the generation of the context DEV_STATE is 2 or more (else returns that halfword): the scan 0x148A8 of the
 * channels 0..3; then, with the bank 0x580 or-ed with 0x40 (its old value restored after), the scan 0x14050 of the channels 0..3.  Returns 0x580. */
uint32_t os_cal_all(void)
{
	uint32_t i, saved;

	if (R16(CHIP_REVISION) < 2)
		return R16(CHIP_REVISION);
	for (i = 0; i < 4; i++)
		os_cal_probe_scan(DEV_STATE, i);
	saved = os_bank_read(0x580);
	os_bank_or(0x580, 0x40);
	for (i = 0; i < 4; i++)
		os_cal_probe_mode(DEV_STATE, i);
	os_bank_write(0x580, saved);
	return 0x580;
}

/* ---- the radio phase-offset capture 0x191C4 */

uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_bank_read(uint32_t n);
uint32_t os_delay(uint32_t n);
uint32_t os_cal_all(void);

#define NCHAIN 4
#define CHAIN(c) (0x100 + ((c) << 8))	/* register page of chain c: the front end registers are 0x2000 + offset in it, the others plain offsets */

/* front end registers of a chain (page | offset) */
#define FE_PD 0x20B4		/* bit 1: set while capturing */
#define FE_MODE 0x20B7		/* bits 3:2: 2 while capturing, 3 afterwards */
#define FE_EN 0x20CD		/* bit 0 */
#define FE_GAIN 0x20D2		/* 0 while capturing, 0x80 afterwards */

/* plain per-chain registers */
#define CH_A 0x194		/* 0x1A */
#define CH_B 0x195		/* 0x5E */
#define CH_C 0x196		/* 0x13 */
#define CH_D 0x197		/* 0 */
#define CH_PH_A 0x147		/* capture result, flag clear: word and lane nibble (the flag-set pair is 0x149 / 0x14A) */
#define CH_PH_B 0x148
#define CH_PH_C 0x149
#define CH_PH_D 0x14A

/* bank registers */
#define BK_CTRL 0x3B8		/* bit 7: capture done */
#define BK_START 0x3B7		/* 0x80 starts the capture, 0 stops it; bits 3:2 are read as phase bits */
#define BK_TRIG 0x3B9		/* bit 2 set when flag is nonzero, bit 3 pulsed after each round, bit 4 polled */
#define BK_3B6 0x3B6		/* bit 4 set during the capture */
#define BK_10B 0x10B		/* bit 7 set during the capture */
#define BK_3CD 0x3CD		/* bits 2:0 set during the capture */
#define BK_652 0x652
#define BK_498 0x498
#define BK_580 0x580		/* bits 2:0 select the value written to 0x3CB */
#define BK_3CB 0x3CB
#define BK_4F 0x4F
#define POLL_DELAY 0x7D0

/* radio register of chain c: (value & keep) | set */
static inline __attribute__((always_inline)) void fe_rmw(uint32_t c, uint32_t reg, uint32_t keep, uint32_t set)
{
	uint32_t a = CHAIN(c) | reg;

	os_reg_write(a, (os_reg_read(a) & keep) | set);
}

/* stock 0x191C4: capture the four chains' phase offsets.  p = radio context, flag = which of the two result register pairs is written (0: 0x147 / 0x148,
 * nonzero: 0x149 / 0x14A), out = four halfwords receiving the offsets of the chains 0..3.  With 3 or more chains the front end of each chain is put in
 * capture state first and restored at the end.  The capture is started in the bank 0x3B7, then repeated until the bank 0x3B8 bit 7 is set: each round
 * waits for the bank 0x3B8 bit 7 or the bank 0x3B9 bit 4, reads the four 4-bit phase codes of the bank registers (0x3B7 / 0x497, 0x3CE / 0x709, 0x3CF / 0x70A,
 * 0x3D0 / 0x70A), writes the code >> 2 and the low two bits << 6 of each to the chain registers and pulses the bit 3 of 0x3B9.  Returns 0.
 * The stock stores the offsets of the last round, or four words of uninitialised stack when 0x3B8 bit 7 is already set before the first round: taken as 0. */
uint32_t os_capture(uint32_t p, uint32_t flag, uint16_t *out)
{
	uint32_t cur[NCHAIN];
	uint32_t code[NCHAIN];
	uint32_t c, t, v;

	for (c = 0; c < NCHAIN; c++)
		cur[c] = 0;
	if (R16(p + DEV_REVISION) >= 3) {
		for (c = 0; c < NCHAIN; c++) {
			fe_rmw(c, FE_PD, 0xFFFFFFFF, 2);
			fe_rmw(c, FE_MODE, 0xF3, 8);
			fe_rmw(c, FE_EN, 0xFFFFFFFF, 1);
			os_reg_write(CHAIN(c) | FE_GAIN, 0);
		}
		os_bank_write(BK_652, R16(p + DEV_REVISION) >= 3 ? 0x9A : 0x30);
	} else {
		os_bank_write(BK_652, 0x30);
	}
	os_bank_write(BK_498, 0x20);
	switch (os_bank_read(BK_580) & 7) {
	case 0:
		v = 0x38;
		break;
	case 1:
		v = 0x4F;
		break;
	case 2:
		v = 0x48;
		break;
	case 4:
		v = 0x49;
		break;
	default:
		v = 0;
		break;
	}
	os_bank_write(BK_3CB, v);
	os_bank_write(BK_4F, 0xA1);
	for (c = 0; c < NCHAIN; c++) {
		os_reg_write(CH_A + (c << 8), 0x1A);
		os_reg_write(CH_B + (c << 8), 0x5E);
		os_reg_write(CH_C + (c << 8), 0x13);
		os_reg_write(CH_D + (c << 8), 0);
	}
	os_delay(10000);
	if (flag != 0) {
		bank_rmw(BK_TRIG, 0xFFFFFFFF, 4);
		for (c = 0; c < NCHAIN; c++) {
			os_reg_write(CH_PH_C + (c << 8), 0x84);
			os_reg_write(CH_PH_D + (c << 8), 0);
		}
	} else {
		bank_rmw(BK_TRIG, 0xFB, 0);
		for (c = 0; c < NCHAIN; c++) {
			os_reg_write(CH_PH_A + (c << 8), 0x84);
			os_reg_write(CH_PH_B + (c << 8), 0);
		}
	}
	bank_rmw(BK_10B, 0xFFFFFFFF, 0x80);
	bank_rmw(BK_3B6, 0xFFFFFFFF, 0x10);
	bank_rmw(BK_3CD, 0xFFFFFFFF, 7);
	os_bank_write(BK_CTRL, 0x38);
	os_cal_all();
	os_delay(1000);
	os_bank_write(BK_START, 0x80);
	os_delay(2000);
	while (!(os_bank_read(BK_CTRL) & 0x80)) {
		/* wait for a capture done flag, then read the phase codes */
		for (;;) {
			t = os_bank_read(BK_CTRL);
			if ((os_bank_read(BK_TRIG) & 0x10) | (t & 0x80))
				break;
			os_delay(POLL_DELAY);
		}
		os_delay(POLL_DELAY);
		t = os_bank_read(0x497);
		code[0] = ((os_bank_read(BK_START) >> 2) & 3) | (t << 2);
		t = os_bank_read(0x3CE);
		code[1] = ((os_bank_read(0x709) >> 2) & 3) | (t << 2);
		t = os_bank_read(0x3CF);
		code[2] = (os_bank_read(0x70A) >> 6) | (t << 2);
		t = os_bank_read(0x3D0);
		code[3] = ((os_bank_read(0x70A) >> 2) & 3) | (t << 2);
		for (c = 0; c < NCHAIN; c++) {
			if (flag != 0) {
				os_reg_write(CH_PH_C + (c << 8), (int32_t)code[c] >> 2);
				os_reg_write(CH_PH_D + (c << 8), (code[c] & 3) << 6);
			} else {
				os_reg_write(CH_PH_A + (c << 8), (int32_t)code[c] >> 2);
				os_reg_write(CH_PH_B + (c << 8), (code[c] & 3) << 6);
			}
			cur[c] = code[c];
		}
		t = os_bank_read(BK_TRIG) | 8;
		os_bank_write(BK_TRIG, t);
		os_delay(10000);
		os_bank_write(BK_TRIG, t & 0xF7);
	}
	for (c = 0; c < NCHAIN; c++)
		out[c] = cur[c];
	os_bank_write(BK_START, 0);
	bank_rmw(BK_10B, 0x7F, 0);
	bank_rmw(BK_3B6, 0xEF, 0);
	bank_rmw(BK_3CD, 0xF8, 0);
	if (R16(p + DEV_REVISION) >= 3) {
		for (c = 0; c < NCHAIN; c++) {
			fe_rmw(c, FE_PD, 0xFD, 0);
			fe_rmw(c, FE_MODE, 0xF3, 0xC);
			fe_rmw(c, FE_EN, 0xFE, 0);
			os_reg_write(CHAIN(c) | FE_GAIN, 0x80);
		}
	}
	return 0;
}

/* ---- the seven-step I/Q search 0x17A58 */

/* stock 0x17A58 (a, p1, p2, p3, p4; the stock pushes r0-r3, r4-fp, lr: r1-r3 and r12 change).  Reads the mode m = bank register 0x580 & 7 (a scale
 * s = 0xA0 / 0x50 / 0x28 / 0x140 for m = 2 / 1 / 0 / 4 and a divider d = 2 / 4 / 8 / 1, else 0 / 0), then for each of the seven steps k (the register pairs
 * T[k] written to 0x740..0x747 after 0x710 = 2, the levels Q[k]) twice (j = 0, 1): programs the unit a (os_pwr_prog(a, 1, 1)), reads 0x580 & 7, sets the
 * bank registers 0x3B8 / 0x2E / 0x30 / 0x70B for the pass (j = 0: 0x3B8 | 0x10, 0x2E & 0x7F then | 0x10, 0x30 = 1, 0x70B = 0; j = 1: 0x3B8 & 0xEF, 0x2E | 0x80
 * then | 0x10, 0x30 / 0x70B from the mode read: 0xFE / 0xFC / 0xF8 / 0xF0 and 0x84 for 0 / 1 / 2 / 4), waits (1000-count delays) with 0x3B7 | 0x80 until bit 7 of 0x3B8,
 * and reads the four signed byte pairs (0x3BC / 0x3BD, 0x3D9 / 0x3DA, 0x3DB / 0x3DC, 0x3DD / 0x3DE) into M[4 j + i] / L[4 j + i]; then un-programs the unit.  For
 * each i the difference e = L[i + 4] - L[i]: when |best[i]| > |e| it takes e, remembers Q[k] in qv[i], and p3[i] / p4[i] receive the halved sums / differences
 * clamped to -0x80..0x7F and wrapped to a byte, three times (sums, then M[i] and L[i], then M[i + 4] and L[i + 4]: the last write wins).  Finally for each i the
 * ROM division of best[i] * 2 * s * 0x10000 * d by -20 * 0x191F (bit 6 of register 0x834 set) or -20 * 0x323D, the correction |qv + q| + 0x80 bounded by 0x10000 and
 * the ratio (0x10000 - c) * 0x100 / (0x10000 + c) bounded by 0xFF give the pair (out[2 i], out[2 i + 1]) = (ratio, 0xFF) or (0xFF, ratio) by the sign of
 * qv[i] (else of q); the pairs are stored as the bytes p1[i] / p2[i].  Returns 0. */
static const uint32_t TT[7][2] = {{0xFF, 0}, {0xFF, 0x54}, {0xFF, 0x99}, {0xFF, 0xFF}, {0x99, 0xFF}, {0x54, 0xFF}, {0, 0xFF}};
static const int32_t QQ[7] = {(int32_t)0xFFFF0000, (int32_t)0xFFFF8000, (int32_t)0xFFFFC000, 0, 0x4000, 0x8000, 0x10000};

/* the signed byte of a bank read */
static inline int32_t sbyte(uint32_t r)
{
	int32_t v = (int32_t)r;

	if (v > 0x7F)
		v -= 0x100;
	return v;
}

/* the clamp to -0x80..0x7F and the wrap of a negative value to a byte, stored in the stock order (low clamp, high clamp, wrap) */
static inline void halve(volatile int32_t *p)
{
	int32_t x = *p;

	x = (x + (int32_t)((uint32_t)x >> 31)) >> 1;
	*p = x;
}

static inline void clamp(volatile int32_t *p)
{
	int32_t x = *p;

	if (x <= -0x80)
		x = -0x80;
	*p = x;
	if (x > 0x7F)
		x = 0x7F;
	*p = x;
}

static inline void wrap(volatile int32_t *p)
{
	int32_t x = *p;

	if (x < 0) {
		x += 0x100;
		*p = x;
	}
}

uint32_t os_cal_scan(uint32_t a, uint8_t *p1, uint8_t *p2, int32_t *p3, int32_t *p4)
{
	int32_t best[4], qv[4], out[8], L[8], M[8], ps[4];
	int32_t sc = 0, dv = 0, den1, den2, k, j, i, n, q, c, r7, fp, v;
	uint32_t m, r4;
	volatile int32_t *V3 = p3, *V4 = p4;

	(void)ps;
	for (i = 0; i < 4; i++) {
		best[i] = 0xFF;
		qv[i] = 0;
	}
	m = os_bank_read(0x580) & 7;
	if (m == 2) {
		sc = 0xA0;
		dv = 2;
	} else if (m == 1) {
		sc = 0x50;
		dv = 4;
	} else if (m == 0) {
		sc = 0x28;
		dv = 8;
	} else if (m == 4) {
		sc = 0x140;
		dv = 1;
	}
	for (k = 0; k < 7; k++) {
		os_bank_write(0x710, 2);
		os_bank_write(0x740, TT[k][0]);
		os_bank_write(0x741, TT[k][1]);
		os_bank_write(0x742, TT[k][0]);
		os_bank_write(0x743, TT[k][1]);
		os_bank_write(0x744, TT[k][0]);
		os_bank_write(0x745, TT[k][1]);
		os_bank_write(0x746, TT[k][0]);
		os_bank_write(0x747, TT[k][1]);
		for (j = 0; j < 2; j++) {
			int32_t *fpp = &M[4 * j], *slp = &L[4 * j];

			os_pwr_prog(a, 1, 1);
			r4 = os_bank_read(0x580) & 7;
			if (j == 0) {
				os_bank_write(0x3B8, os_bank_read(0x3B8) | 0x10);
				os_bank_write(0x2E, os_bank_read(0x2E) & 0x7F);
				os_bank_write(0x2E, os_bank_read(0x2E) | 0x10);
				os_bank_write(0x30, 1);
				os_bank_write(0x70B, 0);
			} else {
				os_bank_write(0x3B8, os_bank_read(0x3B8) & 0xEF);
				os_bank_write(0x2E, os_bank_read(0x2E) | 0x80);
				os_bank_write(0x2E, os_bank_read(0x2E) | 0x10);
				if (r4 == 0) {
					os_bank_write(0x30, 0xFE);
					os_bank_write(0x70B, 0x84);
				} else if (r4 == 1) {
					os_bank_write(0x30, 0xFC);
					os_bank_write(0x70B, 0x84);
				} else if (r4 == 2) {
					os_bank_write(0x30, 0xF8);
					os_bank_write(0x70B, 0x84);
				} else if (r4 == 4) {
					os_bank_write(0x30, 0xF0);
					os_bank_write(0x70B, 0x84);
				}
			}
			os_delay(0x3E8);
			os_bank_write(0x3B7, os_bank_read(0x3B7) | 0x80);
			os_delay(0x3E8);
			v = os_bank_read(0x3B8);
			while (!(v & 0x80)) {
				os_delay(0x3E8);
				v = os_bank_read(0x3B8);
			}
			fpp[3] = sbyte(os_bank_read(0x3DD));
			slp[3] = sbyte(os_bank_read(0x3DE));
			fpp[2] = sbyte(os_bank_read(0x3DB));
			slp[2] = sbyte(os_bank_read(0x3DC));
			fpp[1] = sbyte(os_bank_read(0x3D9));
			slp[1] = sbyte(os_bank_read(0x3DA));
			fpp[0] = sbyte(os_bank_read(0x3BC));
			slp[0] = sbyte(os_bank_read(0x3BD));
			os_pwr_prog(a, 0, 1);
		}
		for (i = 0; i < 4; i++) {
			int32_t l0 = L[i], l1 = L[i + 4], e = l1 - l0, ab = e < 0 ? -e : e, bb = best[i] < 0 ? -best[i] : best[i];

			if (bb <= ab)
				continue;
			best[i] = e;
			qv[i] = QQ[k];
			V3[i] = M[i] + M[i + 4];
			V4[i] = l0 + l1;
			halve(&V3[i]);
			halve(&V4[i]);
			clamp(&V3[i]);
			clamp(&V4[i]);
			wrap(&V3[i]);
			wrap(&V4[i]);
			V3[i] = M[i];
			V4[i] = l0;
			clamp(&V3[i]);
			clamp(&V4[i]);
			wrap(&V3[i]);
			wrap(&V4[i]);
			V3[i] = M[i + 4];
			V4[i] = l1;
			clamp(&V3[i]);
			clamp(&V4[i]);
			wrap(&V3[i]);
			wrap(&V4[i]);
		}
	}
	den1 = -20 * 0x191F;
	den2 = -20 * 0x323D;
	for (i = 0; i < 4; i++) {
		int32_t bit;

		bit = os_bank_read(0x834) & 0x40;
		n = best[i] * 2 * sc * 0x10000 * dv;
		if (bit)
			fp = sdiv(n, den1);
		else
			fp = sdiv(n, den2);
		ps[i] = fp;
		r7 = qv[i];
		c = r7 + fp;
		if (c < 0)
			c = -c;
		c += 0x80;
		if (c > 0x10000)
			c = 0x10000;
		q = sdiv((0x10000 - c) * 0x100, 0x10000 + c);
		if (q > 0xFF)
			q = 0xFF;
		if (r7 < 0 || (r7 == 0 && fp < 0)) {
			out[2 * i] = 0xFF;
			out[2 * i + 1] = q;
		} else if (r7 == 0 && fp == 0) {
			out[2 * i] = 0xFF;
			out[2 * i + 1] = 0xFF;
		} else {
			out[2 * i] = q;
			out[2 * i + 1] = 0xFF;
		}
	}
	p1[0] = out[0];
	p2[0] = out[1];
	p1[1] = out[2];
	p2[1] = out[3];
	p1[2] = out[4];
	p2[2] = out[5];
	p1[3] = out[6];
	p2[3] = out[7];
	return 0;
}
