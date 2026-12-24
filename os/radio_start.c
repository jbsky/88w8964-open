/* radio_start.c - start and retune of the radio front end */
#include "map.h"
#include "firmware.h"

/* ---- the radio front-end start-up 0x19ED8 and its chain probe 0x19938 */

uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_reg_or(uint32_t a, uint32_t b);
uint32_t os_reg_bic(uint32_t a, uint32_t b);
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
void os_bank_or(uint32_t n, uint32_t v);
void os_bank_bic(uint32_t n, uint32_t v);
void os_bank_load(const uint16_t *p);
uint32_t os_delay(uint32_t n);
uint32_t os_radio_clock_set(const uint8_t *p, uint32_t on);
uint32_t os_setup_save(void);
uint32_t os_phy_reset(void);
uint32_t os_mode_tune(const uint8_t *p, uint32_t q);
void os_cal_probe_scan(uint32_t ctx, uint32_t ch);

#define NCHAINS 4

#define BANK_MODE 0x580
#define BANK_CTRL 0xDD

uint32_t os_chan_tune(uint32_t ctx);
/* radio register r of chain c: chains are 0x100 apart, the first one at 0xA00 (control registers) or 0x100 (probe registers 0x40xx) */
#define CTRL(c, r) (0xA00 + ((c) << 8) + (r))
#define PROBE(c, r) ((0x100 + ((c) << 8)) | (r))

/* ------------------------------------------------------------------ 0x19938 */
#define SEED_TAB 0x19C18u	/* four bytes in the stock code: the test patterns 0x40 0x50 0x60 0x70 */
#define PICK_TAB 0x19C1Cu	/* sixteen bytes: for each mask of the four patterns that read mostly 1, the pattern left in the register */
#define HITS_TAB 0x6F024u	/* a word per chain: the hit count of each pattern, one byte each */
#define PROBE_SAVE 0x4035	/* register saved and restored (single chain) */
#define PROBE_DATA 0x4013	/* pattern register */
#define PROBE_STAT 0x4002	/* status register, bit 0 sampled */
#define PROBE_SAMPLES 255

/* write pattern to the probe register of chain c and count the samples of the status bit 0 (255 reads, delay of 10 after each) */
static inline uint32_t probe_hits(uint32_t c, uint32_t pattern)
{
	uint32_t n = 0, i;

	os_reg_write(PROBE(c, PROBE_DATA), pattern);
	for (i = 0; i < PROBE_SAMPLES; i++) {
		n += os_reg_read(PROBE(c, PROBE_STAT)) & 1;
		os_delay(10);
	}
	return n;
}

/* single chain: test each of the four patterns on chain c (hit counts into HITS_TAB[c], one byte each), then leave in the register the pattern chosen by the mask of
 * the patterns with more than 127 hits, and record the mask in byte c of PROBE_MASK + 0x40 */
static inline void probe_chain(uint32_t c)
{
	uint32_t mask = 0, k, n;

	for (k = 0; k < 4; k++) {
		n = probe_hits(c, R8(SEED_TAB + k));
		R32(HITS_TAB + 4 * c) = R32(HITS_TAB + 4 * c) | (n << (8 * k));
		mask |= (n > 0x7F) << k;
	}
	mask &= 0xFF;
	os_reg_write(PROBE(c, PROBE_DATA), R8(SEED_TAB + R8(PICK_TAB + mask)));
	R32(CAL_CHAIN_MASKS) = R32(CAL_CHAIN_MASKS) | (mask << (8 * c));
}

/* several chains; read again before each use, as the stock does */
static inline uint32_t after_rev_1(const uint8_t *p)
{
	return R16((uintptr_t)p + DEV_REVISION) > 1;
}

/* stock 0x19938 (p).  Probes the four chains of the radio context p with the front end clocked.  With a single chain (halfword +0xA of 0 or 1) the four words of HITS_TAB
 * are cleared and the register 0x4035 of each chain saved; 0x9A68 runs on p; the clock block is switched on (0xA474); the banked registers 0x2E / 0x2F / 0x30 / 0x13F / 0x562 /
 * 0x652 are set to 0x10 / 0x80 / 0x20 / 0 / 0x10 / 0x50.  From the revision 2 of the chip on: bit 7 of 0x580 is raised, bit 6 of 0x4013 of each chain and 0x148A8 (p, chain) follow;
 * single chain: probe_chain() of each chain.  The clock block goes off, the banked registers return to 0 / 0 / 1 / 0 / 0 / 0, and the saved registers 0x4035 are restored with
 * 0x4551 = 1 (single chain only).  Nothing is returned (the only caller ignores r0). */
void os_chain_probe(const uint8_t *p)
{
	uint8_t saved[NCHAINS] = {0};
	uint32_t c;

	if (!after_rev_1(p)) {
		for (c = 0; c < NCHAINS; c++)
			R32(HITS_TAB + 4 * c) = 0;
	}
	os_chan_tune((uint32_t)(uintptr_t)p);
	if (!after_rev_1(p)) {
		for (c = 0; c < NCHAINS; c++)
			saved[c] = os_reg_read(PROBE(c, PROBE_SAVE));
		os_reg_write(0x4535, 0xCC);
		os_reg_write(0x4551, 0);
	}
	os_radio_clock_set(p, 1);
	os_bank_write(0x2E, 0x10);
	os_bank_write(0x2F, 0x80);
	os_bank_write(0x30, 0x20);
	os_bank_write(0x13F, 0);
	os_bank_write(0x562, 0x10);
	os_bank_write(0x652, 0x50);
	if (after_rev_1(p))
		os_bank_or(BANK_MODE, 0x80);
	for (c = 0; c < NCHAINS; c++) {
		if (after_rev_1(p)) {
			os_reg_or(PROBE(c, PROBE_DATA), 0x40);
			os_cal_probe_scan((uint32_t)(uintptr_t)p, c);
		} else {
			probe_chain(c);
		}
	}
	os_radio_clock_set(p, 0);
	if (!after_rev_1(p)) {
		for (c = 0; c < NCHAINS; c++)
			os_reg_write(PROBE(c, PROBE_SAVE), saved[c]);
	}
	os_bank_write(0x2E, 0);
	os_bank_write(0x2F, 0);
	os_bank_write(0x30, 1);
	os_bank_write(0x13F, 0);
	os_bank_write(0x562, 0);
	os_bank_write(0x652, 0);
	if (!after_rev_1(p))
		os_reg_write(0x4551, 1);
}

/* ------------------------------------------------------------------ 0x19ED8 */
/* control registers of chain c (CTRL), offsets */
#define R_CTRL 0x03		/* bits 1 and 3: handshake requests */
#define R_PWR 0x05		/* 0x3B written once on chain 0 */
#define R_BUSY_B 0x0B		/* bit 7: handshake flag of the front end */
#define R_BUSY_E 0x0E		/* bits 3, 6, 7: ready flags */
#define R_FLAG 0x1F		/* bit 7 pulsed on chain 0 at the start */
#define R_STAT 0x1B		/* strobe acknowledge, same bit as R_STROBE */
#define R_STROBE 0x20
#define R_STEP 0x402C		/* PROBE(c, R_STEP) = 0x412C, 0x422C, .. : bits 4-5 select the step of a strobe sequence */
#define STROBE_POLLS 1000	/* bounded polls of the strobes of the first two groups */

/* same wait on the register r of each of the four chains, with the chain 0 value of r given */
static inline void all_wait_set(uint32_t r, uint32_t m)
{
	uint32_t c;

	for (c = 0; c < NCHAINS; c++)
		wait_set(r + (c << 8), m);
}

static inline void all_or(uint32_t r, uint32_t m)
{
	uint32_t c;

	for (c = 0; c < NCHAINS; c++)
		os_reg_or(r + (c << 8), m);
}

/* bit m of the strobe register of chain c raised, then lowered when its acknowledge bit is up (unbounded) */
static inline void strobe(uint32_t c, uint32_t m)
{
	os_reg_or(CTRL(c, R_STROBE), m);
	wait_set(CTRL(c, R_STAT), m);
	os_reg_bic(CTRL(c, R_STROBE), m);
}

/* same, the acknowledge read at most 1001 times */
static inline void strobe_bounded(uint32_t c, uint32_t m)
{
	uint32_t n = 0, v;

	os_reg_or(CTRL(c, R_STROBE), m);
	v = os_reg_read(CTRL(c, R_STAT));
	while (!(v & m) && n++ < STROBE_POLLS)
		v = os_reg_read(CTRL(c, R_STAT));
	os_reg_bic(CTRL(c, R_STROBE), m);
}

/* bit m of the bank register 0x580: raised from the revision 2 of the chip on, lowered before */
static inline void mode_bit(const uint8_t *p, uint32_t m)
{
	if (R16((uintptr_t)p + DEV_REVISION) > 1)
		os_bank_or(BANK_MODE, m);
	else
		os_bank_bic(BANK_MODE, m);
}

/* the strobe m on each chain with the step field of R_STEP at 1, 2 then 3 (bits 4-5 cleared first, set to 3 the last time) */
static inline void step_pass(uint32_t m)
{
	uint32_t c, x;

	for (c = 0; c < NCHAINS; c++) {
		x = PROBE(c, R_STEP);
		os_reg_bic(x, 0x30);
		os_reg_or(x, 0x10);
		strobe(c, m);
		os_reg_bic(x, 0x30);
		os_reg_or(x, 0x20);
		strobe(c, m);
		os_reg_or(x, 0x30);
		strobe(c, m);
	}
}

/* the four handshakes of the start-up: the ready flags of the four chains (E bit 6, B bit 7), the request bit 3 of R_CTRL, the flags dropped (B bit 7), the request
 * withdrawn, E bit 7 up, bit 1 of chain 0 requested with 0x3B in R_PWR, and E bit 3 up */
static inline void handshake(void)
{
	uint32_t c;

	all_wait_set(CTRL(0, R_BUSY_E), 0x40);
	all_wait_set(CTRL(0, R_BUSY_B), 0x80);
	all_or(CTRL(0, R_CTRL), 8);
	all_or(CTRL(0, R_BUSY_E), 0x40);
	for (c = 0; c < NCHAINS; c++)
		wait_clear(CTRL(c, R_BUSY_B), 0x80);
	for (c = 0; c < NCHAINS; c++)
		os_reg_bic(CTRL(c, R_CTRL), 8);
	all_wait_set(CTRL(0, R_BUSY_E), 0x80);
	os_reg_or(CTRL(0, R_CTRL), 2);
	os_reg_write(CTRL(0, R_PWR), 0x3B);
	all_wait_set(CTRL(0, R_BUSY_E), 8);
}

/* stock 0x19ED8 (p).  Radio front-end start-up of the context p.  When the word PHY_UP is not 0 the PHY is reset first (0x13BD8) and bit 7 of 0xA1F pulsed.  The ready
 * flags of the four chains are awaited and the handshake run (handshake()).  Bit 7 of the bank register 0x580 is raised, and on each chain the strobe 0x10 is run with a
 * bounded wait; bit 7 of 0x580 follows the revision of the chip (mode_bit), the chain probe 0x19938 runs, bit 6 of 0x580 is raised and the strobe
 * 0x20 run bounded, bit 6 follows the revision.  From the revision 2 on the tuning 0x19C8C runs on each chain.  Then the strobes 0x80 and 0x40 run on each chain through
 * the three steps of the field 0x412C (step_pass), bit 1 of the bank register 0xDD being cleared between the two.  The bank setup 0x1381C follows, the bank
 * registers 0x288 /
 * 0x28B cleared, 0x28C = 0xC0, 0x451 |= 0x38, 0x80 |= 0xC0, the word REG_RADIO_CTRL_3 set to 0xF100F1, the PHY reset when it was not done at the start, and the
 * bank table LIST_START
 * loaded.  Returns 0. */
uint32_t os_radio_start(const uint8_t *p)
{
	uint32_t c;

	if (R32(PHY_UP)) {
		os_phy_reset();
		os_reg_write(CTRL(0, R_FLAG), os_reg_read(CTRL(0, R_FLAG)) | 0x80);
		os_reg_write(CTRL(0, R_FLAG), os_reg_read(CTRL(0, R_FLAG)) & 0x7F);
	}
	handshake();
	os_bank_or(BANK_MODE, 0x80);
	for (c = 0; c < NCHAINS; c++)
		strobe_bounded(c, 0x10);
	mode_bit(p, 0x80);
	os_chain_probe(p);
	os_bank_or(BANK_MODE, 0x40);
	for (c = 0; c < NCHAINS; c++)
		strobe_bounded(c, 0x20);
	mode_bit(p, 0x40);
	if (R16((uintptr_t)p + DEV_REVISION) > 1) {
		for (c = 0; c < NCHAINS; c++)
			os_mode_tune(p, c);
	}
	step_pass(0x80);
	os_bank_write(BANK_CTRL, os_bank_read(BANK_CTRL) & 0xFD);
	step_pass(0x40);
	os_setup_save();
	os_bank_write(0x288, 0);
	os_bank_write(0x28B, 0);
	os_bank_write(0x28C, 0xC0);
	os_bank_write(0x451, os_bank_read(0x451) | 0x38);
	os_bank_write(0x80, os_bank_read(0x80) | 0xC0);
	R32(REG_RADIO_CTRL_3) = 0xF100F1;
	if (!R32(PHY_UP))
		os_phy_reset();
	os_bank_load((const uint16_t *)LIST_START);
	return 0;
}

/* ---- the radio retune sweeps 0x1D254 and 0x1CF34 */

uint32_t os_rx_enable(uint32_t x);
uint32_t os_reg_list_play(const uint16_t *p);
uint32_t os_reg_list_pick(const uint8_t *p);
uint32_t os_reg_init(void);
uint32_t os_reg_cfg(const uint8_t *p);
uint32_t os_bank_mode(uint32_t p, uint32_t q);
uint32_t os_radio_calib(uint32_t p);
uint32_t os_temp_diff(void);
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c);

/* fields of the radio context p */
#define P_BAND 0x1E	/* halfword: 0 = both sweeps, 1 = first sweep only, 2 = second sweep only */
#define P_KEY_LO 0xE0	/* word: key handed to the retune (a band id) */
#define P_KEY 0xE8	/* word: key high part / flag */
#define P_MODE 0xEC	/* word: mode index */

#define NCHAIN 4
#define REG_CTRL_OFF 0x1F		/* per chain (0xA00 + 0x100 * c): bit 4 = test mode, bit 5 = pulse */
#define POLL_MAX 10000

/* stock rodata of 0x1D254: five band ids (the last one, 0xB8, is swept twice only) and four mode indexes */
#define BAND_IDS 0x1D3B4u
#define MODE_IDS 0x1D3B0u
#define NBAND 5
#define LAST_BAND 0xB8

uint32_t os_chan_setup(uint32_t ctx);
uint32_t os_phy_cal_band0(uint32_t p, uint32_t run);
uint32_t os_phy_cal_band1(uint32_t p, uint32_t run);
uint32_t os_cal_run_full(uint32_t p, uint32_t which);
uint32_t os_cal_all(void);

/* stock 0x1D254 calls 0x1CF34 on a context it has just programmed */
uint32_t os_retune(uint32_t p);

/* program the context for one (band, mode) pair and run the retune: stock 0x8B4C then 0x1CF34 */
static void retune(uint32_t p, uint32_t mode)
{
	R32(p + P_MODE) = mode;
	os_chan_setup(p);
	os_retune(p);
}

/* stock 0x1D254: sweep the retune over the band ids and mode indexes of the rodata tables.  p = radio context.  Returns 0.  Nothing is done for fewer than 2 chains. */
uint32_t os_sweep(uint32_t p)
{
	uint32_t band, i, n;

	if (R16(p + DEV_REVISION) < 2)
		return 0;
	if (R16(p + P_BAND) <= 1) {
		R32(p + P_KEY) = 1;
		for (band = 0; band < NBAND; band++) {
			R32(p + P_KEY_LO) = R8(BAND_IDS + band);
			n = R8(BAND_IDS + band) == LAST_BAND ? 2 : 4;
			i = 0;
			do
				retune(p, R8(MODE_IDS + i));
			while (++i < n);
		}
		R32(p + P_MODE) = 0;
	}
	if (R16(p + P_BAND) == 0 || R16(p + P_BAND) == 2) {
		R32(p + P_KEY_LO) = 6;
		R32(p + P_KEY) = 0;
		for (i = 0; i < 2; i++)
			retune(p, R8(MODE_IDS + i));
		R32(p + P_MODE) = 0;
	}
	return 0;
}

static inline uint32_t chain_ctrl(uint32_t c)
{
	return 0xA00 + (c << 8) + REG_CTRL_OFF;
}

/* control register of chain c rewritten as (value & keep) | set */
static inline void ctrl_rmw(uint32_t c, uint32_t keep, uint32_t set)
{
	os_reg_write(chain_ctrl(c), (os_reg_read(chain_ctrl(c)) & keep) | set);
}

/* register 0x4047 | (0x100 + c * 0x100) of each of the 4 chains: set or clear bit 5 */
static inline void chain_bit5(int set)
{
	uint32_t c;

	for (c = 0; c < NCHAIN; c++) {
		if (set)
			os_reg_or((0x100 + (c << 8)) | 0x4047, 0x20);
		else
			os_reg_bic((0x100 + (c << 8)) | 0x4047, 0x20);
	}
}

/* stock 0x1CF34: retune the radio to the (key +0xE8, band +0xE0, mode +0xEC) of the context p.  p = radio context.  Returns 1 for fewer than 2 chains
 * (nothing done), else 0.  With the IRQs masked: the busy bit 28 of REG_BUSY is waited for (at most 10001 reads), the calibration 0x1C244 runs, the
 * mode routine 0x19760 (or the chains' test-mode bit toggled) and the register lists of the band / mode are written, the chains' bit 5 is pulsed. */
uint32_t os_retune(uint32_t p)
{
	uint32_t mode, rec, probe, sav_a644, irq, tab_lo, c, n, h;

	R32(CAL_RUNS) = R32(CAL_RUNS) + 1;
	mode = R32(p + P_MODE);
	if (R16(p + DEV_REVISION) < 2)
		return 1;
	rec = os_rec_find_freq(R32(p + P_KEY), R8(p + P_KEY_LO), 0);
	if (rec == 0xFF)
		rec = 1;
	probe = os_temp_diff();
	R32(TEMP_LEVELS + 16 * rec + 4 * R16(COL_INDEX + 2 * R32(p + P_MODE))) = probe;
	irq = cpsr_read();
	cpsr_write_c(irq | 0xC0);
	os_rx_enable(0);
	R32(REG_RADIO_CTRL) = R32(REG_RADIO_CTRL) | 4;
	sav_a644 = R32(REG_TIMER_ON);
	R32(REG_TIMER_ON) = R32(REG_TIMER_ON) & ~1u;
	R32(REG_CTRL) = R32(REG_CTRL) | 0x30;
	for (n = POLL_MAX; R32(REG_BUSY) & 0x10000000; n--) {
		if (n == 0)
			break;
		os_spin();
	}
	os_radio_calib(p);
	tab_lo = R8(COL_INDEX + 2 * R32(p + P_MODE));
	if (R32(p + P_KEY_LO) == 6 || R32(p + P_KEY_LO) == 0x24 || R32(TEMP_CAL_ASKED) != 0) {
		os_bank_mode(p, tab_lo);
	} else {
		for (c = 0; c < NCHAIN; c++)
			ctrl_rmw(c, 0xFFFFFFFF, 0x10);
		for (c = 0; c < NCHAIN; c++)
			ctrl_rmw(c, 0xEF, 0);
	}
	os_reg_cfg((const uint8_t *)(uintptr_t)p);
	chain_bit5(1);
	os_phy_cal_band0(p, 1);
	os_phy_cal_band1(p, 1);
	os_reg_list_pick((const uint8_t *)(uintptr_t)p);
	if (R32(p + P_KEY) == 0) {
		os_reg_list_play((const uint16_t *)LIST_BAND2);
		if (R32(p + P_MODE) == 1)
			os_reg_list_play((const uint16_t *)LIST_BAND2_40);
	} else if (R32(p + P_KEY) == 1) {
		os_reg_list_play((const uint16_t *)LIST_BAND5);
		if (R32(p + P_MODE) == 1) {
			os_reg_list_play((const uint16_t *)LIST_BAND5_40);
		} else if (R32(p + P_MODE) == 4) {
			os_reg_list_play((const uint16_t *)LIST_BAND5_80);
		} else if (R32(p + P_MODE) == 5) {
			h = R16(p + DEV_REVISION);
			os_reg_list_play((const uint16_t *)(h >= 3 ? LIST_BAND5_160_REV3 : LIST_BAND5_160));
		}
	}
	os_cal_run_full(p, R8(COL_INDEX + 2 * R32(p + P_MODE)));
	for (c = 0; c < NCHAIN; c++) {
		ctrl_rmw(c, 0xFFFFFFFF, 0x20);
		ctrl_rmw(c, 0xDF, 0);
	}
	chain_bit5(0);
	os_reg_init();
	if (mode >= 4)
		os_cal_all();
	R32(REG_CTRL) = R32(REG_CTRL) & ~0x30u;
	R32(REG_TIMER_ON) = sav_a644;
	os_rx_enable(1);
	cpsr_write_c(irq);
	return 0;
}

uint32_t os_radio_start(const uint8_t *p);
uint32_t os_cal_run_again(uint32_t p, uint32_t full);
uint32_t os_banks_run(const uint8_t *p);
uint32_t os_temp_base_read(void);

#define P_E4 0xE4	/* word: cleared before the sweeps */
#define SWEEP_MODES 0x1B11Cu	/* stock rodata of 0x1AECC: the four mode indexes 0, 1, 4, 5 */
#define GAIN_ROWS 84
#define GAIN_REG_A 0x4696Fu	/* stock bytes: low part of the per-chain gain registers read back */
#define GAIN_REG_B 0x46972u

/* one sweep pass of 0x1AECC: for the first n mode indexes, run the band routine 0x9A68 and the bank routine 0x19760 */
static void sweep_modes(uint32_t p, uint32_t n)
{
	uint32_t i;

	for (i = 0; i < n; i++) {
		R32(p + P_MODE) = R8(SWEEP_MODES + i);
		os_chan_tune(p);
		os_bank_mode(p, i);
	}
	R32(p + P_MODE) = 0;
}

/* stock 0x1AECC: full radio calibration.  p = radio context.  Starts the radio (0x19ED8); for each of the 4 chains clears bit 2 of register 0x1D, reads the
 * two gain registers and copies them (7 bits) to 0x209B / 0x209C and to every row of the tables CAL_LEVELS_1 / CAL_LEVELS_2.  Then, as the band selector +0x1E
 * asks (0 = both), the 4 modes on band 0x24 (key 1) and the first 2 modes on band 6 (key 0); then the phy calibrations, a pulse of bit 5 of each
 * chain's control register, and the bank run 0x1ACD4.  Returns 0. */
uint32_t os_cal_full(uint32_t p)
{
	uint32_t c, row, a, b, hi;

	R32(p + P_E4) = 0;
	os_radio_start((const uint8_t *)(uintptr_t)p);
	for (c = 0; c < NCHAIN; c++) {
		os_reg_bic((0xA00 + (c << 8)) | 0x1D, 4);
		hi = (c << 8) + 0x100;
		a = os_reg_read(R8(GAIN_REG_A) | hi | 0x2000);
		b = os_reg_read(R8(GAIN_REG_B) | hi | 0x2000);
		os_reg_write(0x209B | hi, a & 0x7F);
		os_reg_write(0x209C | hi, b & 0x7F);
		for (row = 0; row < GAIN_ROWS; row++) {
			R32(CAL_LEVELS_1 + 16 * row + 4 * c) = a;
			R32(CAL_LEVELS_2 + 16 * row + 4 * c) = b;
		}
	}
	if (R16(p + P_BAND) == 1 || R16(p + P_BAND) == 0) {
		R32(p + P_KEY) = 1;
		R32(p + P_KEY_LO) = 0x24;
		sweep_modes(p, 4);
	}
	if (R16(p + P_BAND) == 2 || R16(p + P_BAND) == 0) {
		R32(p + P_KEY_LO) = 6;
		R32(p + P_KEY) = 0;
		sweep_modes(p, 2);
	}
	os_phy_cal_band0(p, 0);
	os_phy_cal_band1(p, 0);
	os_cal_run_again(p, 0);
	for (c = 0; c < NCHAIN; c++) {
		ctrl_rmw(c, 0xFFFFFFFF, 0x20);
		ctrl_rmw(c, 0xDF, 0);
	}
	os_banks_run((const uint8_t *)(uintptr_t)p);
	return 0;
}

#define P_BAND_CUR 0x138	/* word: band id in use */
#define BBREG RADIO_REGS	/* baseband registers, word i at BBREG + 4 * i */
#define BB_HOLD (RADIO_REGS + 0xA20)

static void bb_list(uint32_t l)
{
	for (;; l += 4)	{
		if (R16(l) == 0xFF && R16(l + 2) == 0xFF)
			break;
		R32(BBREG + 4 * R16(l)) = R16(l + 2);
	}
}

/* byte snapshot of the baseband registers named by n entries at t, or zeros when the flag is clear */
static void bb_snap(uint32_t t, uint32_t n, uint32_t on)
{
	uint32_t i;

	for (i = 0; i < n; i++)
		R8(t + 4 * i + 2) = on ? R32(BBREG + 4 * R16(t + 4 * i)) & 0xFF : 0;
}

/* stock 0xCB78: radio bring-up.  p = radio context.  Sets the band (6 with key 0 for the selector +0x1E == 2, else 0x24 with key 1), writes the
 * baseband register lists if asked, runs the full calibration 0x1AECC with the register 0xA0004A20 held at 0 (and restored), sets the channel of the
 * context DEV_STATE, snapshots the baseband registers of the tables LIST_KEPT / LIST_KEPT_2, records the probe 0xAB10 and runs the retune sweep 0x1D254.
 * Returns what 0x1D254 returns. */
uint32_t os_radio_up(uint32_t p)
{
	uint32_t band, hold, on;

	R32(p + P_E4) = 0;
	R32(p + P_MODE) = 0;
	if (R16(p + P_BAND) == 2) {
		R32(p + P_KEY) = 0;
		band = 6;
	} else {
		R32(p + P_KEY) = 1;
		band = 0x24;
	}
	R32(p + P_KEY_LO) = band;
	R32(p + P_BAND_CUR) = band;
	if (R32(IO_WRITE_ON))
		bb_list(LIST_START);
	if (R16(p + DEV_REVISION) == 0 && R32(IO_WRITE_ON))
		bb_list(LIST_START_REV0);
	if (R16(p + DEV_REVISION) <= 1)
		R32(CAL_USABLE) = 0;
	hold = R32(IO_READ_ON) ? R32(BB_HOLD) & 0xFF : 0;
	if (R32(IO_WRITE_ON))
		R32(BB_HOLD) = 0;
	os_cal_full(p);
	if (R32(IO_WRITE_ON))
		R32(BB_HOLD) = hold;
	os_chan_setup(DEV_STATE);
	on = R32(IO_READ_ON);
	bb_snap(LIST_KEPT, 11, on);
	bb_snap(LIST_KEPT_2, 2, on);
	R32(LISTS_KEPT) = 1;
	on = os_temp_base_read();
	R32(PHY_UP) = 1;
	R32(TEMP_BASE) = on;
	return os_sweep(p);
}
