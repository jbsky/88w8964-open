/* cal_phy.c - radio calibration: gains and PHY captures of the four chains */
#include "map.h"
#include "firmware.h"

uint32_t os_cal_all(void);
uint32_t os_delay(uint32_t n);
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
uint32_t os_reg_write(uint32_t a, uint32_t v);
void os_pwr_tab(uint32_t p, uint32_t a, uint32_t b, uint32_t c, uint32_t e);

/* banked registers touched by the measurement */
#define BK_CTRL 0x3B8	/* bit 7 = done, bit 4 = run */
#define BK_START 0x3B7
#define BK_A 0x2E
#define BK_B 0x30
#define BK_C 0x70B
#define BK_D 0x3B9
#define BK_E 0x67E

/* one result triple of the measurement: three banked registers x, y, z (in read order); the 6 low bits of x go to *lo and the low nibble of y over z to *wide */
static inline void read_triple(uint32_t x, uint32_t y, uint32_t z, uint32_t *wide, uint32_t *lo)
{
	uint32_t vx = os_bank_read(x), vy = os_bank_read(y), vz = os_bank_read(z);

	*wide = vz + ((vy & 0xF) << 8);
	*lo = vx & 0x3F;
}

/* stock 0x1514C: p = the radio context (r0), mode = r1.  Runs the on-chip measurement of the four chains: the power table 0x1332C(p, 2, 0, mode, 1) is loaded, six banked
 * registers are saved (0x3B8, 0x2E, 0x30, 0x70B, 0x3B9, 0x67E), the measurement is configured (0x2D = 0x40, 0x652 = 0x50, 0x10B bit 7, 0x3B5 = 1, 0x3CC = 7, 0x3B8 bit 4 and
 * 0x2E bit 7 cleared, 0x30 = 0x10, 0x3B9 = 0x80, 0x67E bit 1 set then bit 0 cleared, 0x3C0 = 0x3C1 = 0, 0x70B = 0x88), the stock 0x14D40 runs, delay 100, 0x3B7 = 0x80 starts
 * the measurement and 0x3B8 bit 7 is polled (delay 2 between reads) without a limit.  For each of the four chains three registers (0x3C8.., 0x48E.., 0x491.., 0x494..) give
 * wide[i] = third + (low nibble of second << 8) and lo[i] = first & 0x3F.  The start and configuration registers are cleared and the saved six restored.  Returns 0. */
uint32_t os_chain_meas(uint32_t p, uint32_t mode, uint32_t *lo, uint32_t *wide)
{
	uint32_t s_ctrl, s_a, s_b, s_c, s_d, s_e;

	os_pwr_tab(p, 2, 0, mode, 1);
	s_ctrl = os_bank_read(BK_CTRL);
	s_a = os_bank_read(BK_A);
	s_b = os_bank_read(BK_B);
	s_c = os_bank_read(BK_C);
	s_d = os_bank_read(BK_D);
	s_e = os_bank_read(BK_E);

	os_bank_write(0x2D, 0x40);
	os_bank_write(0x652, 0x50);
	bank_rmw(0x10B, ~0u, 0x80);
	os_bank_write(0x3B5, 1);
	os_bank_write(0x3CC, 7);
	bank_rmw(BK_CTRL, 0xEF, 0);
	bank_rmw(BK_A, 0x7F, 0);
	os_bank_write(BK_B, 0x10);
	os_bank_write(BK_D, 0x80);
	bank_rmw(BK_E, ~0u, 2);
	bank_rmw(BK_E, 0xFE, 0);
	os_bank_write(0x3C0, 0);
	os_bank_write(0x3C1, 0);
	os_bank_write(BK_C, 0x88);
	os_cal_all();
	os_delay(100);
	os_bank_write(BK_START, 0x80);
	while (!(os_bank_read(BK_CTRL) & 0x80))
		os_delay(2);

	read_triple(0x3C8, 0x3C9, 0x3CA, &wide[0], &lo[0]);
	read_triple(0x48E, 0x48F, 0x490, &wide[1], &lo[1]);
	read_triple(0x491, 0x492, 0x493, &wide[2], &lo[2]);
	read_triple(0x494, 0x495, 0x496, &wide[3], &lo[3]);

	os_bank_write(BK_START, 0);
	os_bank_write(0x3B5, 0);
	os_bank_write(0x3B6, 0);
	os_bank_write(0x3CC, 0);
	os_bank_write(BK_CTRL, s_ctrl);
	os_bank_write(BK_A, s_a);
	os_bank_write(BK_B, s_b);
	os_bank_write(BK_C, s_c);
	os_bank_write(BK_D, s_d);
	os_bank_write(BK_E, s_e);
	return 0;
}

#define NCHAIN 4
#define NSTEP 7		/* trial offsets -3 .. +3 */
#define STEP_BASE 3
#define GAIN_REG_A 0x209B	/* per chain, in the bank 0x100 * (chain + 1) */
#define GAIN_REG_B 0x209C
#define SCORE_NONE 10000
#define SPREAD_NONE 1000

static inline uint32_t gain_reg(uint32_t chain, uint32_t reg)
{
	return (0x100 + (chain << 8)) | reg;
}

/* the trial that fits chain k best: among the trials whose spread (lo) is the smallest of the row, the first one with the smallest score (wide) below SCORE_NONE;
 * 0 when there is none */
static inline uint32_t best_trial(const int32_t *score, const int32_t *spread)
{
	int32_t low = SPREAD_NONE, best = SCORE_NONE;
	uint32_t j, idx = 0;

	for (j = 0; j < NSTEP; j++)
		if (spread[j] < low)
			low = spread[j];
	for (j = 0; j < NSTEP; j++) {
		if (score[j] < best && spread[j] == low) {
			best = score[j];
			idx = j;
		}
	}
	return idx;
}

/* stock 0x15420: p = the radio context (r0), mode = r1, tab_a / tab_b = the four gain bytes of each of the two register sets (r2, r3), adj_a / adj_b = whether each set is
 * adjusted (two stack arguments).  For each trial offset d = -3 .. +3 the registers 0x209B / 0x209C of the four chains (bank 0x100 * (chain + 1)) get tab[chain] (+ d when the
 * set is adjusted) | 0x80, and the measurement 0x1514C(p, mode) yields for each chain a score (wide) and a spread (lo).  Per chain the best trial is chosen (see best_trial) and,
 * for each adjusted set, its index - 3 is added to the gain byte (tab_a[k] then tab_b[k] stored per chain).  Returns 0. */
uint32_t os_gain_scan(uint32_t p, uint32_t mode, uint8_t *tab_a, uint8_t *tab_b, uint32_t adj_a, uint32_t adj_b)
{
	int32_t score[NCHAIN][NSTEP], spread[NCHAIN][NSTEP];
	uint32_t wide[NCHAIN], lo[NCHAIN], j, k;

	for (j = 0; j < NSTEP; j++) {
		uint32_t d = j - STEP_BASE;

		for (k = 0; k < NCHAIN; k++) {
			os_reg_write(gain_reg(k, GAIN_REG_A), (tab_a[k] + (adj_a ? d : 0)) | 0x80);
			os_reg_write(gain_reg(k, GAIN_REG_B), (tab_b[k] + (adj_b ? d : 0)) | 0x80);
		}
		os_chain_meas(p, mode, lo, wide);
		for (k = 0; k < NCHAIN; k++) {
			score[k][j] = wide[k];
			spread[k][j] = lo[k];
		}
	}
	for (k = 0; k < NCHAIN; k++) {
		uint32_t idx = best_trial(score[k], spread[k]);

		if (adj_a)
			tab_a[k] = idx + tab_a[k] - STEP_BASE;
		if (adj_b)
			tab_b[k] = idx + tab_b[k] - STEP_BASE;
	}
	return 0;
}

uint64_t os_int_to_double(uint32_t x);
uint64_t os_dadd(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint64_t os_dmul(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint64_t os_dcmp_reversed_key(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint32_t os_dround(uint32_t lo, uint32_t hi);
uint32_t os_gain_adj(uint32_t a, uint32_t b, uint32_t i, uint32_t c, uint32_t d);

#define GAIN_LIMITS 0x46A58u	/* limit words: four for the set A, four for the set B */
#define GAIN_MIN 6		/* a trial byte is accepted in [GAIN_MIN, GAIN_MIN + GAIN_SPAN) */
#define GAIN_SPAN 0x74
#define GAIN_CLAMP 0x20
#define TARGET_HI 0x40500000u	/* 64.0 */
#define SCALE_HI 0x3FF40000u	/* 1.25 */

typedef uint64_t dbl;	/* an IEEE double as returned by the soft-float helpers */

#define LO(x) ((uint32_t)(x))
#define HI(x) ((uint32_t)((x) >> 32))

/* the trial gain byte for the correction x: round(1.25 * x + t) & 0xFF */
static inline uint32_t trial_byte(int32_t x, dbl t)
{
	dbl m = os_int_to_double(x);

	m = os_dmul(LO(m), HI(m), 0, SCALE_HI);
	m = os_dadd(LO(m), HI(m), LO(t), HI(t));
	return os_dround(LO(m), HI(m)) & 0xFF;
}

static inline int trial_ok(uint32_t b)
{
	return b - GAIN_MIN < GAIN_SPAN;
}

/* One set (A or B) of one chain: t = ref - 1.25 * s8(meas) where ref = the low 7 bits of the reference byte; the correction g (the limit word *lim, signed) is tried as +g
 * then -g (-g then +g when t >= 64.0); a trial byte inside [6, 0x7A) ends the search.  When both fail, a limit above 0x20 is lowered to 0x20 (stored back in *lim) and the
 * pair is tried once more; a limit of 0x20 or less ends the whole calibration (*done set).  Returns the last trial byte. */
static inline uint32_t fit_gain(uint32_t ref_byte, uint32_t meas_byte, int32_t *lim, int *done)
{
	dbl m = os_int_to_double(s8(meas_byte)), r, t;
	uint64_t k;
	int32_t first, second;
	uint32_t b;

	m = os_dmul(LO(m), HI(m), 0, SCALE_HI);
	r = os_int_to_double(ref_byte & 0x7F);
	t = os_dadd(LO(r), HI(r), LO(m), HI(m) ^ 0x80000000u);	/* ref - m */
	k = os_dcmp_reversed_key(LO(t), HI(t), 0, TARGET_HI);
	for (;;) {
		first = *lim;
		second = -*lim;
		if (LO(k) >= HI(k)) {
			first = -*lim;
			second = *lim;
		}
		b = trial_byte(first, t);
		if (trial_ok(b))
			return b;
		b = trial_byte(second, t);
		if (trial_ok(b))
			return b;
		if (*lim <= GAIN_CLAMP) {
			*done = 1;
			return b;
		}
		*lim = GAIN_CLAMP;
	}
}

/* stock 0x15898: p = the radio context (r0), meas_a / meas_b = four words each, whose low bytes are the measured gain bytes (r1, r2), c = the table row (r3), mode
 * = the stack
 * argument.  For each chain the gain bytes of the two register sets are fitted (fit_gain, against the reference tables CAL_LEVELS_1 / CAL_LEVELS_2 of the mode, row
 * c and the
 * halfword COL_INDEX[+0xEC of p]; the limits are the words 0x46A58 / 0x46A68), kept in GAIN_STEP_REGS_B / GAIN_STEP_REGS_D and written with bit 7 to the registers
 * 0x209B / 0x209C of the bank
 * 0x100 * (chain + 1).  A fit that cannot be brought into range returns 1 (set A) or 2 (set B) at once.  Then the power table 0x1332C(p, 0, c, mode, 0) is loaded, the
 * on-chip measurement is started (the stock 0x14D40 runs first, the bit 7 of 0x3B8 is waited for) and its readings go through os_gain_adj for the four chains
 * (limits as left by the fits); the bytes it leaves (GAIN_STEP_REGS_A / GAIN_STEP_REGS_C) are put in meas_a / meas_b and the banked registers 0x3C4.. , the scan
 * 0x15420 runs four times
 * (adjust A, B, A, B) and the chosen bytes are copied to the reference tables.  Returns 0. */
uint32_t os_gain_cal(uint32_t p, uint32_t *meas_a, uint32_t *meas_b, uint32_t c, uint32_t mode)
{
	int32_t lim_a[NCHAIN], lim_b[NCHAIN];
	uint32_t ref_a = CAL_LEVELS_1 + 192 * mode + 16 * c + 48 * R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
	uint32_t ref_b = CAL_LEVELS_2 + 192 * mode + 16 * c + 48 * R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
	uint32_t ga, gb, i, a, b;
	int done = 0;

	for (i = 0; i < NCHAIN; i++) {
		lim_a[i] = R32(GAIN_LIMITS + 4 * i);
		lim_b[i] = R32(GAIN_LIMITS + 0x10 + 4 * i);
	}
	for (i = 0; i < NCHAIN; i++) {
		ga = fit_gain(R8(ref_a + 4 * i), (uint8_t)meas_a[i], &lim_a[i], &done);
		if (done)
			return 1;
		gb = fit_gain(R8(ref_b + 4 * i), (uint8_t)meas_b[i], &lim_b[i], &done);
		if (done)
			return 2;
		R8(GAIN_STEP_REGS_B + i) = ga;
		R8(GAIN_STEP_REGS_D + i) = gb;
		os_reg_write(gain_reg(i, GAIN_REG_A), ga | 0x80);
		os_reg_write(gain_reg(i, GAIN_REG_B), gb | 0x80);
	}

	os_pwr_tab(p, 0, c & 0xFF, mode, 0);
	os_bank_write(0x3B5, 0);
	os_bank_write(0x3CC, 0);
	bank_rmw(0x3B6, ~0u, 0x20);
	bank_rmw(0x3CD, ~0u, 0x70);
	os_bank_write(BK_CTRL, 0x18);
	bank_rmw(BK_D, 0xF8, 2);
	bank_rmw(0x3B6, 0xF0, 0xF);
	bank_rmw(0x10B, ~0u, 0x80);
	os_cal_all();
	os_delay(1000);
	os_bank_write(BK_START, 0x80);
	while (!(os_bank_read(BK_CTRL) & 0x80))
		os_delay(2);

	for (i = 0; i < NCHAIN; i++) {
		/* the readout registers of the chain: 0x3C2 / 0x3C3, then 0x3EB / 0x3EC, 0x3ED / 0x3EE, 0x3EF / 0x3F0 */
		uint32_t reg = i == 0 ? 0x3C2 : 0x3EB + 2 * (i - 1);

		a = os_bank_read(reg);
		b = os_bank_read(reg + 1);
		os_gain_adj(a, b, i, lim_a[i], lim_b[i]);
		meas_a[i] = R8(GAIN_STEP_REGS_A + i);
		meas_b[i] = R8(GAIN_STEP_REGS_C + i);
	}
	os_bank_write(BK_START, 0);
	os_bank_write(0x3B6, 0);
	os_bank_write(0x3CD, 0);
	bank_rmw(0x803, 0xFB, 0);
	os_bank_write(0x3C4, meas_a[0]);
	os_bank_write(0x3C5, meas_b[0]);
	os_bank_write(0x3F1, meas_a[1]);
	os_bank_write(0x3F2, meas_b[1]);
	os_bank_write(0x3F3, meas_a[2]);
	os_bank_write(0x3F4, meas_b[2]);
	os_bank_write(0x48C, meas_a[3]);
	os_bank_write(0x48D, meas_b[3]);

	os_gain_scan(p, mode, (uint8_t *)GAIN_STEP_REGS_B, (uint8_t *)GAIN_STEP_REGS_D, 1, 0);
	os_gain_scan(p, mode, (uint8_t *)GAIN_STEP_REGS_B, (uint8_t *)GAIN_STEP_REGS_D, 0, 1);
	os_gain_scan(p, mode, (uint8_t *)GAIN_STEP_REGS_B, (uint8_t *)GAIN_STEP_REGS_D, 1, 0);
	os_gain_scan(p, mode, (uint8_t *)GAIN_STEP_REGS_B, (uint8_t *)GAIN_STEP_REGS_D, 0, 1);
	bank_rmw(0x803, ~0u, 4);
	for (i = 0; i < NCHAIN; i++) {
		R32(ref_a + 4 * i) = R8(GAIN_STEP_REGS_B + i);
		R32(ref_b + 4 * i) = R8(GAIN_STEP_REGS_D + i);
	}
	return 0;
}

/* ---- the two twin PHY capture passes 0x16264 / 0x16BDC and their callers */

void os_cal_probe_scan(uint32_t ctx, uint32_t ch);
void os_cal_probe_mode(uint32_t ctx, uint32_t ch);
void os_bank_or(uint32_t n, uint32_t v);
uint32_t os_median(uint32_t n, uint8_t *buf);
uint32_t os_reg_read(uint32_t a);
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_bank_setup(void);
void os_bank_tab_service(const uint8_t *p);
uint32_t os_bank_tab_rows(uint32_t p);
uint32_t os_gain_cal(uint32_t p, uint32_t *meas_a, uint32_t *meas_b, uint32_t c, uint32_t mode);

#define P_KEY_LO 0xE0	/* byte of p */
#define P_KEY 0xE8	/* word of p: record key */

#define BANK_MODE 0x580
#define BANK_SAVE 0x8BA
#define BANK_CTRL 0xDD
#define BANK_START 0x3B7	/* capture start (bit 7 written) */
#define BANK_DONE 0x3B8		/* capture status, bit 7 = done */

/* What differs between the twin passes: the pair of control registers cleared first, the pair then armed (value |= arm1 / arm2, and cleared again at the end), the first
 * of the eight capture registers (lo, lo+1) and (hi .. hi+5), the 12-byte result record, and the second argument of the power table (the band 0 or 1). */
struct cap_cfg {
	uint16_t clear1, clear2;
	uint16_t arm1, arm2;
	uint8_t arm1_set, arm2_set;
	uint16_t lo, hi;
	uint32_t rec;
	uint32_t band;
};

/* One capture of the PHY for radio context p, antenna ant (low byte) and record index idx.  The power table 0x1332C is loaded for (p, band, ant, idx); with the mode word
 * of p at 4 or more the bank register 0x8BA is parked at 0x40 (restored before the medians) and bit 1 of 0xDD is cleared then set.  The control registers are armed, the
 * clock of the stock 0x148A8 / 0x14050 context DEV_STATE is run from the revision 2 of the chip on, then bit 7 of 0x3B8 is awaited (delay 2 per poll) and the eight capture
 * registers are read into two 4-byte arrays and, a second time, into the 12-byte record (the antenna four times, then the eight bytes).  Each of out1[0..3] / out2[0..3]
 * (words) gets the median of one sample, the sample itself.  Returns 0.
 * Odd stock: the capture loop is a do-while whose counter wraps at 256 and exits after the first pass, so only entry 0 is ever written. */
static inline uint32_t phy_capture(uint32_t p, uint32_t *out1, uint32_t *out2, uint32_t ant, uint32_t idx, const struct cap_cfg *c)
{
	uint8_t a[4] = {0, 0, 0, 0}, b[4] = {0, 0, 0, 0};
	uint32_t wide = R32(p + DEV_WIDTH) >= 4, saved = 0, k, ch, clk, v0, v1;
	uint32_t regs[8] = {c->lo, c->lo + 1, c->hi, c->hi + 1, c->hi + 2, c->hi + 3, c->hi + 4, c->hi + 5};

	R32(c->rec) = 0;
	R32(c->rec + 4) = 0;
	R32(c->rec + 8) = 0;
	os_pwr_tab(p, c->band, ant & 0xFF, idx, 0);
	if (wide) {
		saved = os_bank_read(BANK_SAVE);
		os_bank_write(BANK_SAVE, 0x40);
		bank_rmw(BANK_CTRL, 0xFD, 0);
		bank_rmw(BANK_CTRL, 0xFFFFFFFF, 2);
	}
	os_bank_write(c->clear1, 0);
	os_bank_write(c->clear2, 0);
	bank_rmw(c->arm1, 0xFFFFFFFF, c->arm1_set);
	bank_rmw(c->arm2, 0xFFFFFFFF, 0x70);
	os_bank_write(BANK_DONE, 0x18);
	bank_rmw(0x3B9, 0xF8, 2);
	bank_rmw(0x3B6, 0xF0, 0xC | (wide ? 1 : 3));
	bank_rmw(0x10B, 0xFFFFFFFF, 0x80);

	if (R16(CHIP_REVISION) >= 2) {
		for (ch = 0; ch < 4; ch++)
			os_cal_probe_scan(DEV_STATE, ch);
		clk = os_bank_read(BANK_MODE);
		os_bank_or(BANK_MODE, 0x40);
		for (ch = 0; ch < 4; ch++)
			os_cal_probe_mode(DEV_STATE, ch);
		os_bank_write(BANK_MODE, clk);
	}
	os_delay(1000);
	os_bank_write(BANK_START, 0x80);
	while (!(os_bank_read(BANK_DONE) & 0x80))
		os_delay(2);
	for (k = 0; k < 4; k++) {
		v0 = os_bank_read(regs[2 * k]);
		v1 = os_bank_read(regs[2 * k + 1]);
		a[k] = v0;
		b[k] = v1;
	}
	for (k = 0; k < 4; k++)
		R8(c->rec + k) = ant;
	for (k = 0; k < 8; k++)
		R8(c->rec + 4 + k) = os_bank_read(regs[k]);
	os_bank_write(BANK_START, 0);
	if (wide)
		os_bank_write(BANK_SAVE, saved);
	for (k = 0; k < 4; k++) {
		out1[k] = os_median(1, a + k);
		out2[k] = os_median(1, b + k);
	}
	os_bank_write(c->arm1, 0);
	os_bank_write(c->arm2, 0);
	return 0;
}

/* stock 0x16264 (p, out1, out2, ant, idx): the capture of the first twin (band 0, control registers 0x3B5 / 0x3CC then 0x3B6 / 0x3CD, capture 0x3C2 / 0x3C3 / 0x3EB-0x3F0,
 * record 0x6E820).  out1 / out2 take four words each.  Returns 0. */
uint32_t os_phy_cap_band0(uint32_t p, uint32_t *out1, uint32_t *out2, uint32_t ant, uint32_t idx)
{
	static const struct cap_cfg cfg = {0x3B5, 0x3CC, 0x3B6, 0x3CD, 0x20, 0x70, 0x3C2, 0x3EB, 0x6E820, 0};

	return phy_capture(p, out1, out2, ant, idx, &cfg);
}

/* stock 0x16BDC (p, out1, out2, ant, idx): the twin of 0x16264 for band 1 (control registers 0x3B6 / 0x3CD cleared, 0x3B5 / 0x3CC armed, capture 0x3BA / 0x3BB / 0x3D3-0x3D8,
 * record 0x6EACC).  Returns 0. */
uint32_t os_phy_cap_band1(uint32_t p, uint32_t *out1, uint32_t *out2, uint32_t ant, uint32_t idx)
{
	static const struct cap_cfg cfg = {0x3B6, 0x3CD, 0x3B5, 0x3CC, 0x08, 0x70, 0x3BA, 0x3D3, 0x6EACC, 1};

	return phy_capture(p, out1, out2, ant, idx, &cfg);
}

#define MODE_BAND5 5		/* the mode that also runs 0x15898 */

/* the record index of the key of p: the record found for (word +0xE8, byte +0xE0), or 1 when none (0xFF) */
static inline uint32_t rec_index(uint32_t p)
{
	uint32_t r = os_rec_find_freq(R32(p + P_KEY), R8(p + P_KEY_LO), 0);

	return r == 0xFF ? 1 : r;
}

/* the radio register 0x1F of each of the four chains 0xA00 .. 0xD00 rewritten as (value & keep) | set */
static inline void chains_rmw(uint32_t keep, uint32_t set)
{
	uint32_t c;

	for (c = 0; c < 4; c++) {
		uint32_t reg = (0xA00 + (c << 8)) | 0x1F;

		os_reg_write(reg, (os_reg_read(reg) & keep) | set);
	}
}

/* column of the calibration tables for the mode of p */
static inline uint32_t mode_col(uint32_t p)
{
	return R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
}

/* byte k of the cell (row, column h, antenna ant) of table tab */
static inline uint32_t cell(uint32_t tab, uint32_t row, uint32_t h, uint32_t ant, uint32_t k)
{
	return tab + 16 * row + 12 * h + 4 * ant + k;
}

/* the four chain registers 0x2x9B / 0x2x9C (x = 1..4) take the words of the chain tables for (row, column h, antenna ant) | 0x80 */
static inline void chain_regs(uint32_t row, uint32_t h, uint32_t ant)
{
	uint32_t c, t0 = CAL_LEVELS_1 + 64 * row + 48 * h + 16 * ant, t1 = CAL_LEVELS_2 + 64 * row + 48 * h + 16 * ant;

	for (c = 0; c < 4; c++) {
		os_reg_write(0x209B | (0x100 + (c << 8)), R32(t0 + 4 * c) | 0x80);
		os_reg_write(0x209C | (0x100 + (c << 8)), R32(t1 + 4 * c) | 0x80);
	}
}

/* the low bytes of out1 / out2 stored in the cells at rec1 / rec2, interleaved as the stock does */
static inline void store_cells(uint32_t rec1, uint32_t rec2, const uint32_t *out1, const uint32_t *out2)
{
	uint32_t k;

	for (k = 0; k < 4; k++) {
		R8(rec1 + k) = out1[k];
		R8(rec2 + k) = out2[k];
	}
}

/* bank registers written with 0 */
static inline void bank_zero(const uint16_t *regs, uint32_t n)
{
	uint32_t i;

	for (i = 0; i < n; i++)
		os_bank_write(regs[i], 0);
}

static const uint16_t zero_a[8] = {0x3BE, 0x3BF, 0x3DF, 0x3E0, 0x3E1, 0x3E2, 0x3E3, 0x3E4};
static const uint16_t zero_b[8] = {0x3C0, 0x3C1, 0x3E5, 0x3E6, 0x3E7, 0x3E8, 0x3E9, 0x3EA};

/* stock 0x16630 (p, run).  Capture of the band 0 calibration for the mode of p.  Bit 3 of the radio register 0x1F of the four chains is set (before it, when run is
 * set: bit 1
 * of 0xDD is cleared if p has more than one chain and the banks are set up, 0x13D0C) and cleared again at the end.  With run = 0 nothing else happens.  With run
 * set: the record
 * index of p is looked up (default 1), bit 0 of 0x803 and of 0x67E are cleared, the sixteen bank registers 0x3BE.. / 0x3C0.. are zeroed; then for each antenna 0 ..
 * 2 the chain
 * registers are loaded, the capture 0x16264 runs (and 0x15898 for the mode 5) and the four bytes of its out1 / out2 go to the cell (column of the mode, antenna) of
 * the tables CAL_PAIRS_A / CAL_PAIRS_A_2; at the end 0x14E8C.  Returns 0. */
uint32_t os_phy_cal_band0(uint32_t p, uint32_t run)
{
	uint32_t out1[4], out2[4];
	uint32_t idx, row, ant, k;

	for (k = 0; k < 4; k++) {
		out1[k] = 0;
		out2[k] = 0;
	}
	if (run) {
		if (R16(p + DEV_REVISION) > 1)
			bank_rmw(BANK_CTRL, 0xFD, 0);
		os_bank_setup();
	}
	chains_rmw(0xFFFFFFFF, 8);
	if (run) {
		idx = rec_index(p);
		bank_rmw(0x803, 0xFE, 0);
		bank_zero(zero_a, 8);
		bank_rmw(0x67E, 0xFE, 0);
		bank_zero(zero_b, 8);
		row = 3 * idx;
		for (ant = 0; ant < 3; ant++) {
			chain_regs(row, mode_col(p), ant);
			os_phy_cap_band0(p, out1, out2, ant, idx);
			if (R32(p + DEV_WIDTH) == MODE_BAND5)
				os_gain_cal(p, out1, out2, ant, idx);
			store_cells(cell(CAL_PAIRS_A, row, mode_col(p), ant, 0), cell(CAL_PAIRS_A_2, row, mode_col(p), ant, 0), out1, out2);
		}
		os_bank_tab_service((const uint8_t *)p);
	}
	chains_rmw(0xF7, 0);
	return 0;
}

/* byte k of the cell (row, column h, antenna ant) of table tab, read for the bank register pair (reg_a, reg_b): A and B hold the two bytes of one parameter */
static inline void cal_pair(uint32_t row, uint32_t h, uint32_t ant, uint32_t k, uint32_t reg_a, uint32_t reg_b)
{
	os_bank_write(reg_a, R8(cell(CAL_PAIRS_A, row, h, ant, k)));
	os_bank_write(reg_b, R8(cell(CAL_PAIRS_A_2, row, h, ant, k)));
}

/* stock 0x16FA8 (p, run).  Twin of 0x16630 for band 1: same set-up and tail (bit 3 of the radio register 0x1F of the four chains, 0xDD, 0x13D0C, record index,
 * 0x16AE0 at the
 * end instead of 0x14E8C).  For each antenna 0 .. 2: bit 2 of 0x803 is cleared, the bytes of the cell (column of the mode, antenna) of the tables CAL_PAIRS_A /
 * CAL_PAIRS_A_2 go to the
 * bank registers 0x3C4/5, 0x3F1-4, 0x48C/D, the chain registers are loaded, bit 0 of 0x67E is cleared, 0x3C0, 0x3C1 and 0x3E5-0x3EA are zeroed, the capture 0x16BDC
 * runs and
 * the four bytes of its out1 / out2 go to the same cell of the tables CAL_PAIRS_B / CAL_PAIRS_B_2.  Returns 0. */
uint32_t os_phy_cal_band1(uint32_t p, uint32_t run)
{
	uint32_t out1[4], out2[4];
	uint32_t idx, row, ant, k;

	for (k = 0; k < 4; k++) {
		out1[k] = 0;
		out2[k] = 0;
	}
	if (run) {
		if (R16(p + DEV_REVISION) > 1)
			bank_rmw(BANK_CTRL, 0xFD, 0);
		os_bank_setup();
	}
	chains_rmw(0xFFFFFFFF, 8);
	if (run) {
		idx = rec_index(p);
		row = 3 * idx;
		for (ant = 0; ant < 3; ant++) {
			bank_rmw(0x803, 0xFB, 0);
			cal_pair(row, mode_col(p), ant, 0, 0x3C4, 0x3C5);
			cal_pair(row, mode_col(p), ant, 1, 0x3F1, 0x3F2);
			cal_pair(row, mode_col(p), ant, 2, 0x3F3, 0x3F4);
			cal_pair(row, mode_col(p), ant, 3, 0x48C, 0x48D);
			chain_regs(row, mode_col(p), ant);
			bank_rmw(0x67E, 0xFE, 0);
			bank_zero(zero_b, 8);
			os_phy_cap_band1(p, out1, out2, ant, idx);
			store_cells(cell(CAL_PAIRS_B, row, mode_col(p), ant, 0), cell(CAL_PAIRS_B_2, row, mode_col(p), ant, 0), out1, out2);
		}
		os_bank_tab_rows(p);
	}
	chains_rmw(0xF7, 0);
	return 0;
}

/* ---- the PHY calibration pass 0x1835C and its two callers */

uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
uint32_t os_bank_prog(const uint32_t *p);
uint32_t os_bank_tab_passes(uint32_t p);
uint32_t os_cal_scan(uint32_t a, uint8_t *p1, uint8_t *p2, int32_t *p3, int32_t *p4);

/* fields of the radio context p */

#define RESULT_TAB 0x6ED98u	/* 12-byte capture record of the last pass */

#define KEEP_ALL 0xFFFFFFFFu

/* set (set = 2) or clear (set = 0) bit 1 of the radio register 0x1F of each of the four chains 0xA00 .. 0xD00 */
static inline void chains_bit1(uint32_t set)
{
	uint32_t c;

	for (c = 0; c < 4; c++) {
		uint32_t reg = (0xA00 + (c << 8)) | 0x1F;
		uint32_t v = os_reg_read(reg);

		os_reg_write(reg, set ? v | 2 : v & 0xFD);
	}
}

/* byte k of the calibration cell of table tab: row = 3 * record index, column h of the mode, selector sel */
static inline uint32_t cal_byte(uint32_t tab, uint32_t row, uint32_t h, uint32_t sel, uint32_t k)
{
	return R8(tab + 16 * row + 12 * h + 4 * sel + k);
}

/* one bank register pair per table byte k: reg_a gets the byte of table ta, reg_b the byte of table tb */
static inline void cal_pair_of(uint32_t ta, uint32_t tb, uint32_t row, uint32_t h, uint32_t sel, uint32_t k, uint32_t reg_a, uint32_t reg_b)
{
	os_bank_write(reg_a, cal_byte(ta, row, h, sel, k));
	os_bank_write(reg_b, cal_byte(tb, row, h, sel, k));
}

/* stock 0x1835C (p, out1, out2, ant).  One calibration capture of the PHY.  The record index of p is looked up (default 1) and the power table 0x1332C loaded for
 * (p, 2, ant, index); when the mode word +0xEC is 4 or more, the bank register 0x8BA is parked at 0x40 (restored at the end) and bit 1 of 0xDD is cleared then set.
 * The selector sel is 2 when the low two bits of the register 0x21B7 are 0, 1 when they are 1, else 0.  The bytes of the cell (column COL_INDEX[mode], sel) of the tables
 * CAL_PAIRS_A / CAL_PAIRS_A_2 go to the bank registers 0x3C4/5, 0x3F1-4, 0x48C/D, and those of CAL_PAIRS_B / CAL_PAIRS_B_2 to 0x3BE/F, 0x3DF-0x3E4; the chain
 * registers 0x2x9B / 0x2x9C
 * (x = 1..4) take the words of CAL_LEVELS_1 / CAL_LEVELS_2 | 0x80.  The capture is armed (0x3B5, 0x3CC, 0x3B8, 0x3B9, 0x3B6, 0x10B), the clock set from the mode of
 * 0x580 (0x30 = 0xFE /
 * 0xFC / 0xF8 / 0xF0, 0x70B = 0x84), the stock 0x148A8 and 0x14050 run on the context DEV_STATE when its halfword +0xA is above 1, then bit 7 of 0x3B8 is awaited
 * (delay 1000
 * per poll) and 0x3BC, 0x3BD, 0x3D9-0x3DE are read into two 4-byte arrays and, a second time, into the 12-byte record 0x6ED98 (the antenna four times, then the eight
 * bytes).  out1[k] / out2[k] get the median (of one sample, the sample itself) of each array.  Returns 0.
 * Odd stock: the capture loop is a do-while whose counter wraps at 256 and exits after the first pass, so only entry 0 is ever written. */
uint32_t os_phy_cal_capture(uint32_t p, uint8_t *out1, uint8_t *out2, uint32_t ant)
{
	static const uint16_t cap_regs[8] = {0x3BC, 0x3BD, 0x3D9, 0x3DA, 0x3DB, 0x3DC, 0x3DD, 0x3DE};
	uint8_t a[4] = {0, 0, 0, 0}, b[4] = {0, 0, 0, 0};
	uint32_t wide = R32(p + DEV_WIDTH) >= 4, saved = 0, idx, row, h, sel, v, c, k, clk, t0, t1;

	R32(RESULT_TAB) = 0;
	R32(RESULT_TAB + 4) = 0;
	R32(RESULT_TAB + 8) = 0;
	idx = rec_index(p);
	os_bank_write(0x4F, 0xA1);
	os_pwr_tab(p, 2, ant, idx, 0);
	if (wide) {
		saved = os_bank_read(BANK_SAVE);
		os_bank_write(BANK_SAVE, 0x40);
		bank_rmw(BANK_CTRL, 0xFD, 0);
		bank_rmw(BANK_CTRL, KEEP_ALL, 2);
	}
	v = os_reg_read(0x21B7) & 3;
	sel = v == 0 ? 2 : v == 1 ? 1 : 0;
	bank_rmw(0x803, 0xFB, 0);

	row = 3 * idx;
	h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
	cal_pair_of(CAL_PAIRS_A, CAL_PAIRS_A_2, row, h, sel, 0, 0x3C4, 0x3C5);
	cal_pair_of(CAL_PAIRS_A, CAL_PAIRS_A_2, row, h, sel, 1, 0x3F1, 0x3F2);
	cal_pair_of(CAL_PAIRS_A, CAL_PAIRS_A_2, row, h, sel, 2, 0x3F3, 0x3F4);
	cal_pair_of(CAL_PAIRS_A, CAL_PAIRS_A_2, row, h, sel, 3, 0x48C, 0x48D);
	t0 = CAL_LEVELS_1 + 64 * row + 48 * h + 16 * ant;
	t1 = CAL_LEVELS_2 + 64 * row + 48 * h + 16 * ant;
	for (c = 0; c < 4; c++) {
		os_reg_write(0x209B | (0x100 + (c << 8)), R32(t0 + 4 * c) | 0x80);
		os_reg_write(0x209C | (0x100 + (c << 8)), R32(t1 + 4 * c) | 0x80);
	}
	bank_rmw(0x803, 0xFE, 0);
	cal_pair_of(CAL_PAIRS_B, CAL_PAIRS_B_2, row, h, sel, 0, 0x3BE, 0x3BF);
	cal_pair_of(CAL_PAIRS_B, CAL_PAIRS_B_2, row, h, sel, 1, 0x3DF, 0x3E0);
	cal_pair_of(CAL_PAIRS_B, CAL_PAIRS_B_2, row, h, sel, 2, 0x3E1, 0x3E2);
	cal_pair_of(CAL_PAIRS_B, CAL_PAIRS_B_2, row, h, sel, 3, 0x3E3, 0x3E4);

	bank_rmw(0x3B7, 0x7F, 0);
	os_bank_write(0x80, 0xC1);
	os_bank_write(0x7F, 0xFF);
	os_bank_write(0x3B5, 1);
	os_bank_write(0x3CC, 7);
	os_bank_write(0x3B8, 0x18);
	bank_rmw(0x3B9, 0xF8, 2);
	bank_rmw(0x3B6, 0xF0, 0x8C | (wide ? 1 : 3));
	bank_rmw(0x10B, KEEP_ALL, 0x80);

	v = os_bank_read(BANK_MODE) & 7;
	bank_rmw(0x3B8, 0xEF, 0);
	bank_rmw(0x2E, KEEP_ALL, 0x80);
	bank_rmw(0x2E, KEEP_ALL, 0x10);
	if (v == 0 || v == 1 || v == 2 || v == 4) {
		os_bank_write(0x30, v == 0 ? 0xFE : v == 1 ? 0xFC : v == 2 ? 0xF8 : 0xF0);
		os_bank_write(0x70B, 0x84);
	}
	if (R16(CHIP_REVISION) >= 2) {
		for (c = 0; c < 4; c++)
			os_cal_probe_scan(DEV_STATE, c);
		clk = os_bank_read(BANK_MODE);
		os_bank_or(BANK_MODE, 0x40);
		for (c = 0; c < 4; c++)
			os_cal_probe_mode(DEV_STATE, c);
		os_bank_write(BANK_MODE, clk);
	}
	os_delay(1000);
	bank_rmw(0x3B7, KEEP_ALL, 0x80);
	os_delay(1000);
	while (!(os_bank_read(0x3B8) & 0x80))
		os_delay(1000);
	for (k = 0; k < 4; k++) {
		a[k] = os_bank_read(cap_regs[2 * k]);
		b[k] = os_bank_read(cap_regs[2 * k + 1]);
	}
	for (k = 0; k < 4; k++)
		R8(RESULT_TAB + k) = ant;
	for (k = 0; k < 8; k++)
		R8(RESULT_TAB + 4 + k) = os_bank_read(cap_regs[k]);
	bank_rmw(0x3B7, 0x7F, 0);
	if (wide)
		os_bank_write(BANK_SAVE, saved);
	for (k = 0; k < 4; k++) {
		out1[k] = os_median(1, a + k);
		out2[k] = os_median(1, b + k);
	}
	os_bank_write(0x3B5, 0);
	os_bank_write(0x3CC, 0);
	return 0;
}

/* the two output pairs of one capture stored in the result records: rec1 / rec2 cells (4 bytes each), byte k of out1 / out2, interleaved as the stock does */
static inline void store_pair(uint32_t rec1, uint32_t rec2, const uint8_t *out1, const uint8_t *out2)
{
	uint32_t k;

	for (k = 0; k < 4; k++) {
		R8(rec1 + k) = out1[k];
		R8(rec2 + k) = out2[k];
	}
}

/* stock 0x18D38 (p, which).  Full calibration of the chains of p for the slot which (0 or 1).  First use: the two 32-byte tables CAL_SCAN_LOW / CAL_SCAN_HIGH
 * (CAL_SCAN_LOW / 0x130) are filled with
 * 0xFF and the flag CAL_SCAN_DONE set.  The record index of p is looked up (default 1).  When p has more than one chain (halfword +0xA above 1) bit 1 of 0xDD is cleared;
 * bit 1 of the radio register 0x1F of the four chains is set, the banks are set up (0x13D0C), and with more than one chain: for exactly two (+0xA == 2) the scan 0x17A58
 * runs on the rows CAL_SCAN_LOW / CAL_SCAN_HIGH / CAL_SCAN_LOWS / CAL_SCAN_HIGHS selected by the key word +0xE8 and which (and sets the flag again); then the banks
 * are programmed (0x18BF8), the
 * capture 0x1835C runs for ant = 0 and 1 and its bytes go to the record tables CAL_PASSES (out1) and CAL_PASSES + 0xE0 (out2), 8 bytes per (record index, which);
 * then 0x1826C.
 * Bit 1 of the register 0x1F of the four chains is cleared again.  Returns 0. */
uint32_t os_cal_run_full(uint32_t p, uint32_t which)
{
	uint8_t out1[4] = {0, 0, 0, 0}, out2[4] = {0, 0, 0, 0};
	uint32_t idx, key, ant, rec1, rec2;

	if (R32(CAL_SCAN_DONE) == 0) {
		os_memset_lib((uint8_t *)(PHY_CAL + 0x110), 0x20, 0xFF);
		os_memset_lib((uint8_t *)(PHY_CAL + 0x130), 0x20, 0xFF);
		R32(CAL_SCAN_DONE) = 1;
	}
	idx = rec_index(p);
	if (R16(p + DEV_REVISION) > 1)
		bank_rmw(BANK_CTRL, 0xFD, 0);
	chains_bit1(2);
	os_bank_setup();
	if (R16(p + DEV_REVISION) > 1) {
		if (R16(p + DEV_REVISION) < 3) {
			key = R32(p + P_KEY);
			os_cal_scan(p, (uint8_t *)(CAL_SCAN_LOW + 16 * key + 4 * which), (uint8_t *)(CAL_SCAN_HIGH + 16 * key + 4 * which),
					  (int32_t *)(CAL_SCAN_LOWS + 64 * key + 16 * which), (int32_t *)(CAL_SCAN_HIGHS + 64 * key + 16 * which));
			R32(CAL_SCAN_DONE) = 1;
		}
		os_bank_prog((const uint32_t *)p);
		rec1 = CAL_PASSES + 32 * idx + 8 * which;
		rec2 = CAL_PASSES + 0xE0 + 32 * idx + 8 * which;
		for (ant = 0; ant < 2; ant++) {
			os_phy_cal_capture(p, out1, out2, ant);
			store_pair(rec1 + 4 * ant, rec2 + 4 * ant, out1, out2);
		}
		os_bank_tab_passes(p);
	}
	chains_bit1(0);
	return 0;
}

/* stock 0x18F48 (p, full).  Re-run of the capture for the current mode of p.  With full set and more than one chain, bit 1 of 0xDD is cleared; bit 1 of the radio register
 * 0x1F of the four chains is set.  With full set: the record index of p is looked up (default 1), bit 1 of the bank register 0x710 is cleared, the banks are programmed
 * (0x18BF8) and set up (0x13D0C), the capture 0x1835C runs for ant = 0 and 1 and its bytes go to the record tables CAL_PASSES (out1) and CAL_PASSES + 0xE0 (out2) at the
 * column COL_INDEX[mode] (8 bytes per column, 4 per ant); then 0x1826C.  Bit 1 of the register 0x1F of the four chains is cleared again.  Returns 0. */
uint32_t os_cal_run_again(uint32_t p, uint32_t full)
{
	uint8_t out1[4] = {0, 0, 0, 0}, out2[4] = {0, 0, 0, 0};
	uint32_t idx, ant, h;

	if (full && R16(p + DEV_REVISION) > 1)
		bank_rmw(BANK_CTRL, 0xFD, 0);
	chains_bit1(2);
	if (full) {
		idx = rec_index(p);
		bank_rmw(0x710, 0xFD, 0);
		os_bank_prog((const uint32_t *)p);
		os_bank_setup();
		for (ant = 0; ant < 2; ant++) {
			os_phy_cal_capture(p, out1, out2, ant);
			h = R16(COL_INDEX + 2 * R32(p + DEV_WIDTH));
			store_pair(CAL_PASSES + 32 * idx + 8 * h + 4 * ant, CAL_PASSES + 0xE0 + 32 * idx + 8 * h + 4 * ant, out1, out2);
		}
		os_bank_tab_passes(p);
	}
	chains_bit1(0);
	return 0;
}

/* ---- the radio calibration pass 0x1B338 */

uint32_t os_reg_or(uint32_t a, uint32_t b);
uint32_t os_reg_bic(uint32_t a, uint32_t b);
void os_bank_bic(uint32_t n, uint32_t v);
uint32_t os_setup_save(void);
uint32_t os_setup_load(void);
uint32_t os_reg_low2(uint32_t a);
uint32_t os_phy_reset(void);
uint32_t os_phy_cal_band0(uint32_t p, uint32_t run);
uint32_t os_phy_cal_band1(uint32_t p, uint32_t run);

/* fields of the radio context p */

#define CHAIN(c) ((c) << 8)	/* offset of the chain c (0 .. 3) in the register space 0xA00 .. 0xD00 */
#define REG_STATUS 0x0E		/* per chain: bit 3 = clock ready, bit 0 = settled */
#define REG_CTRL_OFF 0x1F		/* per chain: bit 4 = test mode, bit 1 = hold, bit 5 = pulse */
#define REG_TRIG 0x20		/* per chain: calibration triggers, bit 4 / 5 / 6 / 7 */
#define REG_DONE 0x1B		/* per chain: the same bits raised when a trigger completes */
#define REG_PORT 0x05		/* per chain: mode port */
#define REG_CLK 0x102		/* per chain: bit 4 = clock enable */
#define REG_SEL 0x412C		/* per chain, step 0x100: bits 4..5 = calibration step 1, 2, 3 */
#define POLL_MAX 1000		/* a trigger is polled for at most POLL_MAX + 1 reads */

#define SYS_A710 (MAC_REGS + 0x710)
#define SYS_A7E0 (SYS_A710 + 0xD0)

static inline uint32_t chain_reg(uint32_t c, uint32_t reg)
{
	return 0xA00 + CHAIN(c) + reg;
}

/* the same wait, but gives up after POLL_MAX + 1 reads */
static void wait_set_limited(uint32_t a, uint32_t mask)
{
	uint32_t n;

	for (n = 0; n <= POLL_MAX; n++)
		if (os_reg_read(a) & mask)
			break;
}

/* wait for a status bit on the four chains, in order */
static void wait_all_chains(uint32_t mask)
{
	uint32_t c;

	for (c = 0; c < NCHAIN; c++)
		wait_set(chain_reg(c, REG_STATUS), mask);
}

/* raise the trigger bit of chain c, wait for it to complete (up to POLL_MAX + 1 reads when limited), drop it */
static void trigger(uint32_t c, uint32_t bit, uint32_t limited)
{
	os_reg_or(chain_reg(c, REG_TRIG), bit);
	if (limited)
		wait_set_limited(chain_reg(c, REG_DONE), bit);
	else
		wait_set(chain_reg(c, REG_DONE), bit);
	os_reg_bic(chain_reg(c, REG_TRIG), bit);
}

/* trigger bit on each chain, limited wait */
static void trigger_all(uint32_t bit)
{
	uint32_t c;

	for (c = 0; c < NCHAIN; c++)
		trigger(c, bit, 1);
}

/* a bit of BANK_MODE follows the revision of the chip: raised from 2 on, cleared before */
static void follow_revision(uint32_t p, uint32_t bit)
{
	if (R16(p + DEV_REVISION) <= 1)
		os_bank_bic(BANK_MODE, bit);
	else
		os_bank_or(BANK_MODE, bit);
}

/* the three selection steps (1, 2, 3 in bits 4..5 of REG_SEL of the chain) of one trigger bit on chain c */
static void sel_steps(uint32_t c, uint32_t bit)
{
	uint32_t sel = REG_SEL + CHAIN(c);

	os_reg_bic(sel, 0x30);
	os_reg_or(sel, 0x10);
	trigger(c, bit, 0);
	os_reg_bic(sel, 0x30);
	os_reg_or(sel, 0x20);
	trigger(c, bit, 0);
	os_reg_or(sel, 0x30);
	trigger(c, bit, 0);
}

/* the four chains in turn */
static void sel_steps_all(uint32_t bit)
{
	uint32_t c;

	for (c = 0; c < NCHAIN; c++)
		sel_steps(c, bit);
}

/* set or clear a bit of the register REG_CTRL_OFF of each chain */
static void ctrl_bits(uint32_t keep, uint32_t set)
{
	uint32_t c;

	for (c = 0; c < NCHAIN; c++)
		reg_rmw(chain_reg(c, REG_CTRL_OFF), keep, set);
}

/* stock 0x1B338: radio calibration of the four chains of the unit p (r0), when its mode (word +0xEC) is 4 or 5; any other mode returns that mode at once.  The setup is saved
 * and the front end reset, the clock tree is programmed (0x8000A710, 0x8000A7E0), the banked registers 0x451, 0x80, 0xDD set, and the four chains waited for (status bit 3).
 * Then the triggers 0x10, 0x20 are run on each chain (limited wait), the mode bit 7 / 6 of the banked 0x580 following the revision of the chip, and the triggers 0x80, 0x40
 * through the three selection steps of 0x412C.. on each chain (unlimited wait).  0x16630 / 0x16FA8 are run, the banks reloaded, the chains' control register
 * cycled (bit 4, bit 1, bit 5), the clock tree restored, and the chains waited for again (status bit 0) before the ports are released.  Returns the result of the last
 * write (0xD0E = 0x80). */
uint32_t os_radio_cal(uint32_t p)
{
	uint32_t mode = R32(p + DEV_WIDTH), saved580, c;

	if (mode != 4 && mode != 5)
		return mode;
	os_setup_save();
	os_reg_low2(3);
	R32(SYS_A710) = (R32(SYS_A710) & ~0x3FC00u) | 0x2E800;
	R32(SYS_A7E0) = (R32(SYS_A7E0) & ~0xFu) | 0xE;
	os_phy_reset();
	bank_rmw(0x451, ~0u, 0x38);
	bank_rmw(0x80, ~0u, 0xC0);
	bank_rmw(0xDD, ~0u, 0x02);
	R32(REG_RADIO_CTRL_3) = 0x00F100F1;
	wait_all_chains(0x8);

	saved580 = os_bank_read(BANK_MODE);
	os_bank_or(BANK_MODE, 0x80);
	trigger_all(0x10);
	follow_revision(p, 0x80);
	os_bank_or(BANK_MODE, 0x40);
	trigger_all(0x20);
	follow_revision(p, 0x40);

	sel_steps_all(0x80);
	sel_steps_all(0x40);
	os_bank_write(BANK_MODE, saved580);

	ctrl_bits(~0u, 0x10);
	ctrl_bits(0xEF, 0);
	os_phy_cal_band0(p, 0);
	os_phy_cal_band1(p, 0);
	os_bank_setup();
	ctrl_bits(~0u, 0x02);
	ctrl_bits(0xFD, 0);
	for (c = 0; c < NCHAIN; c++) {
		reg_rmw(chain_reg(c, REG_CTRL_OFF), ~0u, 0x20);
		reg_rmw(chain_reg(c, REG_CTRL_OFF), 0xDF, 0);
	}

	os_reg_low2(2);
	R32(SYS_A710) &= ~0x3FC00u;
	R32(SYS_A7E0) &= ~0xFFu;
	for (c = 0; c < NCHAIN; c++)
		reg_rmw(REG_CLK + CHAIN(c), 0xEF, 0);
	R32(REG_RADIO_CTRL_3) &= 0xFF;
	R32(REG_RX_CTRL) = (R32(REG_RX_CTRL) & 0xFF) | 0x8;
	R32(REG_RADIO_CTRL_2) = (R32(REG_RADIO_CTRL_2) & 0xFF) | 0x18;
	R32(REG_RADIO_CTRL) &= 0xFF;
	for (c = 1; c < NCHAIN + 1; c++)
		os_reg_write(chain_reg(c % NCHAIN, REG_PORT), 3);
	for (c = 0; c < NCHAIN; c++)
		os_reg_write(chain_reg(c, REG_PORT), 0);
	os_setup_load();
	wait_all_chains(0x1);
	os_reg_write(0xA0E, 0x80);
	os_reg_write(0xB0E, 0x80);
	os_reg_write(0xC0E, 0x80);
	return os_reg_write(0xD0E, 0x80);
}

/* ---- the gain pair adjust 0x15764 */

/* One half: x = lim - v for a byte v read as signed >= 0, else -(v + lim); the byte A[i] = v + x; the byte B[i] = round(B[i] + 1.25 * x) (os_dround of the sum of the
 * doubles of os_u2d(B[i]) and os_dmul(os_int_to_double(x), 1.25 = 0x3FF4000000000000)). */
static inline void half(uint32_t v, uint32_t lim, uint32_t i, uint32_t A, uint32_t B)
{
	uint32_t x;
	uint64_t m, u, s;

	if (s8(v) >= 0)
		x = lim - (uint32_t)s8(v);
	else
		x = -((uint32_t)s8(v) + lim);
	R8(A + i) = v + x;
	m = os_int_to_double(x);
	m = os_dmul((uint32_t)m, (uint32_t)(m >> 32), 0, 0x3FF40000);
	u = os_u2d(R8(B + i));
	s = os_dadd((uint32_t)u, (uint32_t)(u >> 32), (uint32_t)m, (uint32_t)(m >> 32));
	R8(B + i) = os_dround((uint32_t)s, (uint32_t)(s >> 32));
}

/* stock 0x15764 (a, b, i, c, d; the stock pushes r4-r8, sb, sl, lr: r1-r3 and r12 change; returns 0).  Two gain bytes a, b of the unit i with the limits c, d: the byte
 * pairs at GAIN_STEP_REGS_A / GAIN_STEP_REGS_B (a, c) and GAIN_STEP_REGS_C / GAIN_STEP_REGS_D (b, d). */
uint32_t os_gain_adj(uint32_t a, uint32_t b, uint32_t i, uint32_t c, uint32_t d)
{
	half(a, c, i, GAIN_STEP_REGS_A, GAIN_STEP_REGS_B);
	half(b, d, i, GAIN_STEP_REGS_C, GAIN_STEP_REGS_D);
	return 0;
}
