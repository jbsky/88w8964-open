/* rate.c - rate levels and tables */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- 0xF410 (the 6-byte rate level of a unit, from os_rate_level or a default, adjusted by the kind) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x563C4, 4 B: empty list (terminator only) of os_radio_bank_load: common */
const uint16_t bank_list_563c4[2] NAMED(0x563C4) = {
	0x00FF, 0x00FF
};

/* 0x563C8, 4 B: empty list (terminator only) of os_radio_bank_load: +0xE8 zero */
const uint16_t bank_list_563c8[2] NAMED(0x563C8) = {
	0x00FF, 0x00FF
};

/* 0x563CC, 4 B: empty list (terminator only) of os_radio_bank_load: +0xE8 set */
const uint16_t bank_list_563cc[2] NAMED(0x563CC) = {
	0x00FF, 0x00FF
};

/* 0x563D0, 4 B: empty list (terminator only) of os_radio_bank_load: register list, common */
const uint16_t bank_list_563d0[2] NAMED(0x563D0) = {
	0x00FF, 0x00FF
};

/* 0x563D4, 4 B: empty list (terminator only) of os_radio_bank_load: register list, +0xE8 zero */
const uint16_t bank_list_563d4[2] NAMED(0x563D4) = {
	0x00FF, 0x00FF
};

/* 0x563D8, 4 B: empty list (terminator only) of os_radio_bank_load: register list, +0xE8 set */
const uint16_t bank_list_563d8[2] NAMED(0x563D8) = {
	0x00FF, 0x00FF
};

/* 0x563DC, 4 B: empty list (terminator only) of os_radio_bank_load: loaded when +0xE8 is zero */
const uint16_t bank_list_563dc[2] NAMED(0x563DC) = {
	0x00FF, 0x00FF
};

/* the request of os_rate_level, by value in r0-r3 (same layout as in rate.c) */
typedef struct {
	uint16_t w0;                    /* not read */
	uint16_t key_lo;
	uint16_t key_hi;
	uint8_t chan;
	uint8_t b7;                     /* not read */
	int32_t level;
	uint32_t n;
} level_req;

uint32_t os_rate_level(level_req q, uint32_t mode, uint32_t unused, volatile uint8_t *out, uint32_t unit);
uint32_t os_rf_cfg(uint32_t a, uint32_t b, const uint32_t *t);
void os_rf_bits_on(uint32_t bits);
uint32_t os_delay(uint32_t n);

#define N_TAB   0x46834                 /* 5-byte rows by kind: the n byte of the request */
#define CF_TAB  0x44904                 /* the 6 words of os_rf_cfg for kind 0x1D */

static inline void add16(volatile uint8_t *o, uint32_t d)
{
	uint32_t v = (o[4] | (uint32_t)o[5] << 8) + d;

	o[4] = v;
	o[5] = v >> 8;
}

/* stock 0xF410: p the unit record (key word +0xE8, mode word +0xEC, channel byte +0x138, halfword +0xA), k the kind,
 * unit, lv the level byte (bit 7 extends the sign over the whole word), out the 6 bytes, f a byte (its bit 3 goes into a
 * request word that 0x12300 does not read).  Returns 1 when 0x12300 found nothing (the default 0x3FF, 0, 0x150 / 0x1C0
 * is written), else 0 and its 6 bytes.  Kinds 0x1B and 0x1F add 0x28 to the halfword +4, 0x1C adds 0x60, 0x1D adds 0x10
 * then configures the radio (os_rf_cfg with the table CF_TAB, os_rf_bits_on(0x20000000), a delay). */
uint32_t os_rate_out(uint32_t p, uint32_t k, uint32_t unit, uint32_t lv, volatile uint8_t *out, const uint8_t *f)
{
	uint32_t key = R32(p + DEV_BAND), def = 0;
	uint8_t res[8];
	level_req q;

	q.w0 = 0;
	q.key_lo = key;
	q.key_hi = key >> 16;
	q.chan = R8(p + DEV_CHANNEL_SET);
	q.b7 = 0;
	q.level = (lv & 0x80) ? (lv | 0xFFFFFF00) : lv;
	q.n = R8(N_TAB + 5 * k);
	if (os_rate_level(q, R32(p + DEV_WIDTH), (p & 0xFF00) | ((*f >> 3) & 1), res, unit)) {
		out[4] = res[4];
		out[5] = res[5];
		out[0] = res[0];
		out[1] = res[1];
		out[2] = res[2];
		out[3] = res[3];
	} else {
		uint32_t d = R16(p + DEV_REVISION) > 1 ? 0x150 : 0x1C0;

		out[4] = d;
		out[5] = d >> 8;
		out[0] = 0xFF;
		out[2] = 0;
		out[1] = 0x03;
		def = 1;
		out[3] = 0;
	}
	if (k == 0x1B || k == 0x1F) {
		add16(out, 0x28);
	} else if (k == 0x1C) {
		add16(out, 0x60);
	} else if (k == 0x1D) {
		add16(out, 0x10);
		os_rf_cfg(unit, k, PTR(CF_TAB));
		os_rf_bits_on(0x20000000);
		os_delay(1);
	}
	return def;
}

void os_bank_load(const uint16_t *p);
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
uint32_t os_reg_list_play(const uint16_t *p);
uint32_t os_spectral_running(void);
uint32_t os_chan_cal(uint32_t ch);
uint32_t os_port_settings_load(uint32_t a);
uint32_t os_bank_prof(uint32_t ch);
uint32_t os_reg_pairs(void);
uint32_t os_spectral_channel_note(void);

/* byte-register n of the bank: the low byte replaced by (low & ~clr) | set */
static void bank_clear_set(uint32_t n, uint32_t clr, uint32_t set)
{
	os_bank_write(n, (os_bank_read(n) & ~clr) | set);
}

/* stock 0x537C: p the unit record.  Loads the bank lists 0x563DC (only when the word +0xE8 is 0), LIST_UNIT and LIST_UNIT_2GHZ
 * (+0xE8 0) / LIST_UNIT_5GHZ, then LIST_ATTENUATION when bit 0 of ATTENUATION_ON is set, else four register bytes; the register lists LIST_UNIT_RADIO
 * and 0x563D4 / 0x563D8, five register fields; the channel +0xE0 (+0xC8 when the halfwords CFG_BAND = 1,
 * BOARD_REGION = 0x23 and it is at most 0x1B) is calibrated unless os_spectral_running is set (and the word +0x18
 * of the pointer TASK_TRACE cleared); two last register fields and os_spectral_channel_note.  Returns 1. */
uint32_t os_radio_bank_load(uint32_t p)
{
	uint32_t t6, t5, ch;

	if (R32(p + DEV_BAND) != 0) {
		t6 = LIST_UNIT_5GHZ;
	} else {
		t6 = LIST_UNIT_2GHZ;
		os_bank_load((const uint16_t *)(t6 + 0x14));
	}
	t5 = t6 + 0xC;
	os_bank_load((const uint16_t *)LIST_UNIT);
	os_bank_load((const uint16_t *)t6);
	if (R8(ATTENUATION_ON) & 1) {
		os_bank_load((const uint16_t *)LIST_ATTENUATION);
	} else {
		bank_clear_set(0x5B, 0xFF, 3);
		bank_clear_set(0x2FF, 0xFF, 0xC4);
		bank_clear_set(0x7A, 0xFF, 3);
		bank_clear_set(0x7B, 0xFF, 1);
	}
	os_reg_list_play((const uint16_t *)LIST_UNIT_RADIO);
	os_reg_list_play((const uint16_t *)t5);
	bank_clear_set(0x148, 0, 0x10);
	bank_clear_set(0x1B0, 0x30, 0);
	bank_clear_set(0x1AA, 0xF, 4);
	bank_clear_set(0x1AD, 0x7F, 0);
	bank_clear_set(0x2C, 0, 4);
	ch = R32(p + DEV_CHANNEL);
	if (R16(CFG_BAND) == 1 && R16(BOARD_REGION) == 0x23 && ch <= 0x1B)
		ch += 0xC8;
	if (os_spectral_running() == 0) {
		uint32_t q;

		os_chan_cal(ch);
		q = R32(TASK_TRACE);
		if (q != 0)
			R32(q + TRB_CLEARED_18) = 0;
		os_port_settings_load(ch);
		os_bank_prof(ch);
		os_reg_pairs();
	}
	bank_clear_set(0x305, 0x7F, 0x3E);
	bank_clear_set(0x304, 0x7F, 0x44);
	os_spectral_channel_note();
	return 1;
}

/* ---- 0x10010 and 0x12300 (rate tables), 0x13BD8 (radio reset) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x4695C, 12 B: the halfwords b tried one after the other */
const uint16_t sel_tab_4695c[6] NAMED(0x4695C) = {
	0x0002, 0x0003, 0x0001, 0x0000, 0x0004, 0x0005
};

uint32_t os_rate_base(uint32_t a, uint32_t b);
uint32_t os_chan_map_index(int32_t x, uint32_t a, uint32_t m, uint32_t f);

/* the tables of the lookup, as offsets from the table base (CAL_RATES for the callers) */
#define RATE_MASK_TAB   0x12D38 /* [18 a + 3 b + d]: bit n set when the band n is usable */
#define RATE_CODE_TAB   0x11B80 /* halfwords [432 band + 144 i + 36 a + 6 b + 2 d]: the three rate codes tried */
#define RATE_COUNT_TAB  0x12750 /* [216 band + 72 i + 18 a + 3 b + d]: the number of 8-byte entries of candidate i */
#define RATE_ENTRY_TAB  0         /* 8-byte entries [10368 band + 3456 i + 864 a + 144 b + 24 c + 8 d] */

/* The candidate search shared by 0x10010 and 0x12300 (the stock has it twice: inlined in the second).  The three candidates i = 0..2 (the halfwords at RATE_CODE_TAB for
 * the band / a / b / d; a null one ends the search) give a distance want - rate, the rate of a code being 0xD48006E8(band >= 2, code & 0xFF) and want the one of `code`.
 * A distance 0 stops at once (*kind = 1).  Else the closest negative one and the closest positive one are kept (the first of equal distances wins).  *kind = 2 when only
 * a positive one exists, 3 when only a negative one, else 0 and the negative one is taken if `prefer_below` is set, the positive one if not (no candidate at all gives
 * candidate 0 and a null rate).  The rate of the chosen candidate goes to *ref.  Returns the index of the chosen candidate. */
static uint32_t pick_candidate(uint32_t base, uint32_t band, uint32_t code, uint32_t a, uint32_t b, uint32_t d, uint32_t prefer_below,
			       volatile uint8_t *kind, volatile uint32_t *ref)
{
	uint32_t hi = band >= 2;
	uint32_t want, i, idx = 0, v;
	uint32_t below_n = 0, above_n = 0, below_idx = 0, above_idx = 0, below_rate = 0, above_rate = 0;
	int32_t below_dist = -20000, above_dist = 20000, dist;
	uint32_t rate, exact_rate = 0;
	uint32_t exact = 0;

	want = os_rate_base(hi, code & 0xFF);
	for (i = 0; i < 3; i++) {
		uint32_t p = base + RATE_CODE_TAB + 432 * band + 144 * i + 36 * a + 6 * b + 2 * d;

		v = R8(p) | R8(p + 1) << 8;
		rate = os_rate_base(hi, v & 0xFF);
		dist = (int32_t)(want - rate);
		if (dist == 0) {
			exact = 1;
			exact_rate = rate;
			idx = i;
			break;
		}
		if (v == 0)
			break;
		if (below_dist < dist && dist < 0) {
			below_dist = dist;
			below_rate = rate;
			below_idx = i;
			below_n++;
		} else if (above_dist > dist && dist > 0) {
			above_dist = dist;
			above_rate = rate;
			above_idx = i;
			above_n++;
		}
	}
	if (exact) {
		*kind = 1;
		*ref = exact_rate;
	} else if (below_n == 0 && above_n != 0) {
		*kind = 2;
		idx = above_idx;
		*ref = above_rate;
	} else if (below_n != 0 && above_n == 0) {
		*kind = 3;
		idx = below_idx;
		*ref = below_rate;
	} else {
		*kind = 0;
		if (prefer_below) {
			idx = below_idx;
			*ref = below_rate;
		} else {
			idx = above_idx;
			*ref = above_rate;
		}
	}
	return idx;
}

/* the mask byte of the tables of 0x10010: bit `band` set when the band can be used with a, b, d */
static inline uint32_t rate_usable(uint32_t base, uint32_t band, uint32_t a, uint32_t b, uint32_t d)
{
	return R8(base + RATE_MASK_TAB + 18 * a + 3 * b + d) & (1u << band);
}

/* the number of 8-byte entries of the candidate idx */
static inline uint32_t rate_count(uint32_t base, uint32_t band, uint32_t idx, uint32_t a, uint32_t b, uint32_t d)
{
	return R8(base + RATE_COUNT_TAB + 216 * band + 72 * idx + 18 * a + 3 * b + d);
}

/* stock 0x10010 (11 arguments, the last 7 on the stack).  Looks up, in the table set at `base`, the candidate (pick_candidate: *kind, *ref) for the band `band` (< 7,
 * else 0 is returned) with the code `code`, a, b, d; the mask byte of (a, b, d) must have the bit `band` (else 0 and nothing is stored).  The chosen candidate must
 * hold more than `c` entries (else 0, *kind and *ref are set all the same); its entry c, d (8 bytes) is then stored at `out`.  Returns 1 when stored. */
uint32_t os_pick_rate(uint32_t base, uint32_t band, uint32_t code, volatile uint64_t *out, uint32_t a, uint32_t b, uint32_t c, uint32_t d,
			    volatile uint8_t *kind, uint32_t prefer_below, volatile uint32_t *ref)
{
	uint32_t idx, count, e;

	if (band >= 7)
		return 0;
	if (!rate_usable(base, band, a, b, d))
		return 0;

	idx = pick_candidate(base, band, code, a, b, d, prefer_below, kind, ref);
	count = rate_count(base, band, idx, a, b, d);
	if (count == 0 || count <= c)
		return 0;
	e = base + RATE_ENTRY_TAB + 10368 * band + 3456 * idx + 864 * a + 144 * b + 24 * c + 8 * d;
	*out = (uint64_t)u32(e + 4) << 32 | u32(e);
	return 1;
}

#define PHY_CTRL_A03    0xA03
#define PHY_CTRL_A05    0xA05

/* stock 0x13BD8: puts the radio front end in its reset state.  Always returns 0.  Bit 3 of REG_RX_CTRL is cleared, bit 28 of REG_RADIO_CTRL_3 raised and bit 12
 * cleared, bits 9..10
 * of REG_RADIO_CTRL raised and bits 3..4 of REG_RADIO_CTRL_2 cleared.  Only when the word PHY_UP is not 0 the PHY registers follow: bit 2 of the control 0x10 of
 * each of the four chains
 * 0xA10 / 0xB10 / 0xC10 / 0xD10, bit 1 of 0xA03 cleared, a delay of 10, the value 0x38 in 0xA05 / 0xB05 / 0xC05 / 0xD05, the banked registers 0x288 and 0x28B
 * cleared and 0x28C
 * set to 0xC0, bit 4 then bit 1 of 0xA03 raised and 0x3B in 0xA05. */
uint32_t os_phy_reset(void)
{
	uint32_t chain;

	R32(REG_RX_CTRL) = R32(REG_RX_CTRL) & ~8u;
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) | 0x10000000;
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) & ~0x1000u;
	R32(REG_RADIO_CTRL) = R32(REG_RADIO_CTRL) | 0x600;
	R32(REG_RADIO_CTRL_2) = R32(REG_RADIO_CTRL_2) & ~0x18u;
	if (R32(PHY_UP) == 0)
		return 0;

	for (chain = 0; chain < 4; chain++)
		(void)os_reg_write(0xA10 + (chain << 8), os_reg_read(0xA10 + (chain << 8)) | 4);
	(void)os_reg_bic(PHY_CTRL_A03, 2);
	(void)os_delay(10);
	for (chain = 0; chain < 4; chain++)
		(void)os_reg_write(0xA05 + (chain << 8), 0x38);
	os_bank_write(0x288, 0);
	os_bank_write(0x28B, 0);
	os_bank_write(0x28C, 0xC0);
	(void)os_reg_write(PHY_CTRL_A03, os_reg_read(PHY_CTRL_A03) | 0x10);
	(void)os_reg_or(PHY_CTRL_A03, 2);
	(void)os_reg_write(PHY_CTRL_A05, 0x3B);
	return 0;
}

#define SEL_TAB         0x4695C         /* the halfwords b tried one after the other (six of them) */
#define SEL_COUNT       6
#define LEVEL_ENTRIES   10              /* entries the stock frame holds before they reach its other locals */

/* the request of 0x12300, passed by value in r0-r3 (the stock reads it from its stack copy: its halfword +2 and +4 make the key, the byte +6 the channel) */

/* stock 0x12300 (the request in r0-r3, then 4 stack words: mode, one not read, the 6-byte result, the unit).  Looks for the value of a level in the tables of 0x10010.
 * The key (halfwords +2 and +4 of the request) and the channel give the band (os_rec_find_freq < 7); the mask byte REC_TAB + 0x214 + unit must have its bit, then the
 * 19-byte record of (band, unit) is copied to a local that nothing reads.  For the modes 1, 4 and 5 the channel is replaced by os_chan_map_index (+1 when the key is 0).
 * n is 0, or 1 (2 and more, and a key of 1 with n = 0, give 1); n = 0 forces the mode 0.  Then, one table index t after the other (six tries, from mode & 0xFF, 6 wraps to 0)
 * the halfword b = SEL_TAB[t] is tried: the mask must have the band, pick_candidate must give a candidate with entries (else the next t).  The entries (8 bytes each, filled
 * by 0x10010 for c = 0, 1, ..) carry a level (signed byte +5) and a value (halfword +2 & 0x3FFF).  A request level below the level of entry 0 gives 0.  Else the entries are scanned
 * in order: one at the request level gives its value, one above it gives the value interpolated (ROM division) with the entry before.  Nothing found gives 0, unless an earlier
 * pass found one (the value is then kept).  When the candidate was exact or one-sided (kind != 0) that value is the result; else a second pass runs from the same t with the
 * other side preferred and the two values are interpolated, by the float routines, on the rate of the channel.  The result record is (0xFF, 3, 0, 0, value low, value high)
 * stored in `out`; returns 1.  Returns 0 in every other case. */
uint32_t os_rate_level(level_req q, uint32_t mode, uint32_t unused, volatile uint8_t *out, uint32_t unit)
{
	uint32_t key = q.key_lo | (uint32_t)q.key_hi << 16;
	uint32_t ch = q.chan, n = q.n, band, d, pass, t0, t, k, j, b, idx, cnt, hit = 0, val = 0, pv, target;
	int32_t pl, lv;
	uint32_t slot[2][2];                    /* per pass: the rate of the candidate, the value found */
	uint8_t ent[LEVEL_ENTRIES][8];
	uint8_t rec[19];
	uint8_t kind = 1;

	(void)unused;
	if (key == 1 && n == 0)
		n = 1;
	band = os_rec_find_freq(key, ch, unit);
	if (band >= 7)
		return 0;
	if (!(R8(CAL_RANGES + 0x214 + unit) & (1u << band)))
		return 0;
	(void)os_memmove_lib(rec, (const uint8_t *)(uintptr_t)(CAL_RANGES + 76 * band + 19 * unit), 19);
	d = n < 2 ? n : 1;
	if (mode == 1 || mode == 4 || mode == 5)
		ch = (os_chan_map_index((int32_t)ch, key, mode, mode) + (key == 0)) & 0xFF;
	if (d == 0)
		mode = 0;

	t0 = mode;
	for (pass = 0; pass < 2; pass++) {
		t = t0 & 0xFF;
		for (k = 0; k < SEL_COUNT; k++, t = (t + 1) & 0xFF) {
			if (t == 6)
				t = 0;
			b = R16(SEL_TAB + 2 * t);
			if (!rate_usable(CAL_RATES, band, unit, b, d))
				continue;
			idx = pick_candidate(CAL_RATES, band, ch, unit, b, d, pass != 0, &kind, &slot[pass][0]);
			cnt = rate_count(CAL_RATES, band, idx, unit, b, d);
			if (cnt == 0)
				continue;
			t0 = t;
			for (j = 0; j < cnt; j++)
				(void)os_pick_rate(CAL_RATES, band, ch, (volatile uint64_t *)ent[j], unit, b, j, d, &kind, pass != 0, &slot[pass][0]);

			pl = (int8_t)ent[0][5];
			if (q.level < pl)
				return 0;
			pv = (ent[0][2] | ent[0][3] << 8) & 0x3FFF;
			for (j = 0; j < cnt; j++) {
				uint32_t cur = (ent[j][2] | ent[j][3] << 8) & 0x3FFF;

				lv = (int8_t)ent[j][5];
				if (q.level == lv) {
					hit = 0xFF;
					val = cur;
					break;
				}
				if (q.level < lv) {
					hit = 0xFF;
					val = (uint32_t)sdiv((int32_t)(cur - pv), lv - pl) * (uint32_t)(q.level - pl) + pv;
					break;
				}
				pl = lv;
				pv = cur;
			}
			if (j == cnt && !hit)
				return 0;
			slot[pass][1] = val;
			if (kind != 0)
				goto done;
			break;
		}
		if (k == SEL_COUNT)
			return 0;
	}

	/* both passes done on a two-sided candidate: interpolate between the two on the rate of the channel */
	target = os_rate_base(band >= 2, ch);
	{
		uint32_t f1 = os_i2f(slot[1][0] - slot[0][0]);
		uint32_t f2 = os_i2f(target - slot[0][0]);
		uint32_t r = os_fdiv(f2, f1);
		uint32_t f3 = os_i2f(slot[1][1] - slot[0][1]);

		val = os_f2i(os_fmul(f3, r)) + slot[0][1];
	}
done:
	out[0] = 0xFF;
	out[2] = 0;
	out[4] = val;
	out[1] = 3;
	out[3] = 0;
	out[5] = val >> 8;
	return 1;
}

/* ---- 0x3B988 (the ratio of BCN_LOAD and BCN_LOAD_2 computed, the 16 slots of the table BCN_CHANGED filled with their buffer addresses for each bit set in
 * the word MAC_REGS + 0x380, then the bit 27 of the mask register set) */

uint32_t os_load_measure(uint8_t *load, uint8_t *load2);
uint32_t os_irq_mask_a_set(uint32_t m, uint32_t on);

/* stock 0x3B988: BCN_LOAD_TIMER: the load of the channel (os_load_measure), then the beacons of all the interfaces that are on are to be made again. Returns what
 * os_irq_mask_a_set gives. */
uint32_t os_load_timer_body(void)
{
	uint32_t on = R32(REG_BSS_MAP);
	volatile uint32_t *changed = (volatile uint32_t *)BCN_CHANGED;
	uint32_t n;

	os_load_measure((uint8_t *)BCN_LOAD, (uint8_t *)BCN_LOAD_2);
	for (n = 0; n < 16; n++) {
		if (on & (1u << n))
			changed[n] = n == 0 ? APB_RECORDS : BSS_PARAMS(1) + APB_SIZE * (n - 1);	/* BSS_PARAMS(n), as the stock counts it */
	}
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}
/* ---- 0xEAF8 (loads the rate levels of a unit: the 32-entry level table copied, the out-of-range marks set, then each level turned into the 6-byte
 * setting of its four slots by os_rate_out and written to the slot registers by os_reg_slot) */

uint32_t os_radio_timer_mode(uint32_t unused, uint32_t f);
uint32_t os_cal_loaded_byte(void);
uint32_t os_cal_5ghz_loaded(void);
uint32_t os_cal_2ghz_loaded(void);
uint32_t os_band_slot_get(uint32_t idx, uint8_t *p);
uint32_t os_code_table_reset(void);
uint32_t os_code_table_get(uint32_t d);
uint32_t os_reg_slot(uint32_t i, uint32_t m, const uint8_t *p);
uint32_t os_rate_out(uint32_t p, uint32_t k, uint32_t unit, uint32_t lv, volatile uint8_t *out, const uint8_t *f);

#define OVER_FLAG       0x4677C                 /* set to 1 when one of the levels 7, 11, 15 is above 0x18 */
#define MARKS           0x468D4                 /* bytes +4, +9, +0xE: 7, 0xB, 0xF, or 0x19 when above */

/* stock 0xEAF8: p the unit record (key word +0xE8, mode +0xEC, word +0xF0, channel +0x138).  Switches the timer mode
 * to 1; returns 1 without more when the enable byte of the key (os_cal_5ghz_loaded for key 1, os_cal_2ghz_loaded for
 * key 0) or os_cal_loaded_byte is 0.  Else reads the slot flag of the key into a zeroed word, switches the timer mode
 * to 1 again, copies the level table into a local one (os_code_table_reset, os_code_table_get), forces its entry 0x19 to
 * 0x18, sets the marks, and for each of the 32 levels writes the four slots (masks 1, 2, 4, 8).  Returns 1. */
uint32_t os_rate_tab(uint32_t p)
{
	uint32_t key = R32(p + DEV_BAND), i, u, w = 0;
	int16_t tab[32];
	uint8_t out[4][12];
	static const uint8_t mark[3] = { 4, 9, 0xE };

	os_radio_timer_mode(p, 1);
	if (key == 1) {
		if (!os_cal_5ghz_loaded())
			return 1;
	} else if (key == 0) {
		if (!os_cal_2ghz_loaded())
			return 1;
	}
	if (!os_cal_loaded_byte())
		return 1;
	os_band_slot_get(R32(p + DEV_BAND), (uint8_t *)&w);
	os_radio_timer_mode(p, 1);
	os_code_table_reset();
	os_code_table_get((uint32_t)tab);
	tab[0x19] = 0x18;
	R32(OVER_FLAG) = 0;
	R8(MARKS + 4) = 7;
	R8(MARKS + 9) = 0xB;
	R8(MARKS + 0xE) = 0xF;
	for (i = 0; i < 3; i++)
		if (tab[7 + 4 * i] > 0x18) {
			R8(MARKS + mark[i]) = 0x19;
			R32(OVER_FLAG) = 1;
		}
	for (i = 0; i < 0x20; i++) {
		for (u = 0; u < 4; u++)
			os_rate_out(p, i, u, (uint32_t)(int32_t)tab[i], out[u], (const uint8_t *)&w);
		for (u = 0; u < 4; u++)
			os_reg_slot(i, 1u << u, out[u]);
	}
	return 1;
}
