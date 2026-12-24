/* cal_tlv_load.c - stock 88W8964 ARM functions rewritten in C: region D48, the bank profile loader 0xD480371C. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD4804590, 8 B: name given by os_cal_lookup */
const char s_trpc_d4804590[8] NAMED(0xD4804590) = "trpc";

uint32_t os_bank_rmw(uint32_t a, uint32_t b, uint32_t c);
void os_bank_write(uint32_t n, uint32_t v);

#define PROF_STRIDE 0x12	/* profile record: [0] top channel, [1] low channel, [2..0x11] bank values */
#define PROF_COUNT 5

#define BANK_A 0x3B8
#define BANK_B 0x3D1
#define MASK_B 0x77

/* bank registers first .. first + n - 1 all take the same value */
static inline void bank_fill(uint32_t first, uint32_t n, uint32_t v)
{
	while (n--)
		os_bank_write(first++, v);
}

/* stock 0xD480371C: load the bank profile that covers channel ch.  A record with a zero low channel or 0xFF top channel
 * switches the feature off (two bank read-modify-writes); a channel outside the five records takes the record that follows them. */
uint32_t os_bank_prof(uint32_t ch)
{
	const uint8_t *r = (const uint8_t *)R32(PROF_RATES);
	uint32_t i;

	if (R8(CFG_WIDTH) != 6)
		r += R8(CFG_WIDTH) == 0 ? 0x90 : 0x48;
	if (R16(CFG_BAND) == 1) {
		for (i = 0; i < PROF_COUNT; i++, r += PROF_STRIDE) {
			if (r[1] == 0 || r[0] == 0xFF) {
				os_bank_rmw(BANK_A, 0, 3);
				return os_bank_rmw(BANK_B, 0, MASK_B);
			}
			if (r[1] <= ch && r[0] >= ch)
				break;
		}
	}
	os_bank_write(0x3BE, r[2]);
	os_bank_write(0x3BF, r[3]);
	os_bank_write(0x3DF, r[4]);
	os_bank_write(0x3E0, r[5]);
	os_bank_write(0x3E1, r[6]);
	os_bank_write(0x3E2, r[7]);
	os_bank_write(0x3E3, r[8]);
	os_bank_write(0x3E4, r[9]);
	bank_fill(0x67F, 5, r[0xA]);
	bank_fill(0x687, 5, r[0xB]);
	bank_fill(0x68F, 5, r[0xC]);
	bank_fill(0x697, 5, r[0xD]);
	bank_fill(0x6AE, 5, r[0xE]);
	bank_fill(0x6B6, 5, r[0xF]);
	bank_fill(0x6BE, 5, r[0x10]);
	bank_fill(0x6C6, 5, r[0x11]);
	os_bank_rmw(BANK_A, 3, 0);
	return os_bank_rmw(BANK_B, MASK_B, 0);
}

/* ------------------------------------------------------------------------------------------------------------------------ 0xD4804D38 */
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
uint8_t *os_copy6(const uint8_t *src, uint8_t *dst);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
uint32_t os_cpsr_mask_d4(uint32_t m);

#define TLV_REC_FIXED 0x104	/* item records, 10 bytes each, by type: 1, 2 and 4 */
#define TLV_REC_FIXED2 0x10E
#define TLV_REC_LIST 0x118
#define TLV_CLEAR 0x238		/* 16 bytes cleared when a type 2 item arrives */
#define REC_HALF 2		/* record: halfword from header bytes 2..3, byte from header byte 4, type, byte, halfword */
#define REC_B4 4
#define REC_TYPE 5
#define REC_B6 6
#define REC_B7 7		/* type 4 only */
#define REC_H8 8
#define ITEM_HDR 6		/* item header: 2 bytes, halfword, byte, type */
#define SC_COUNT 8		/* word: number of 6-byte addresses of a type 4 item (zero when more than one) */
#define SYS_FLAGS 0x300
#define SYS_FLAGS_VAL 0xC0621B6Eu
#define CLEAR_BASE 0xD480FCDBu	/* 0x80 groups of 0x1C bytes in which two bytes are cleared */
#define CLEAR_GROUPS 0x80
#define CLEAR_STRIDE 0x1C
#define IRQ_OFF 0x80

static inline uint32_t rec_half(const uint8_t *h, uint32_t o)
{
	return h[o] | h[o + 1] << 8;
}

/* a fixed record (type 1 or 2) from the item header h and the 4-byte payload q */
static inline void fill_rec(uint32_t rec, const uint8_t *h, uint32_t type, const uint8_t *q)
{
	R16(rec + REC_HALF) = rec_half(h, 2);
	R8(rec + REC_B4) = h[4];
	R8(rec + REC_TYPE) = type;
	R8(rec + REC_B6) = q[0];
	R16(rec + REC_H8) = rec_half(q, 2);
}

/* stock 0xD4804D38: walk a list of typed items (6-byte header, then a payload) after the 12-byte header of p, store them in their
 * records and fill the result block.  Types: 1 = record + both timers latched, 2 = record + a halfword and 16 bytes cleared,
 * 4 = record + a list of 6-byte addresses + 128 groups cleared + timer block reset; any other type only counts in the OR.
 * Returns the address of the result block + 0xC (nothing meaningful: r0 is left there by the stock). */
uint32_t os_measure_ask(uint32_t p)
{
	const uint8_t *q = (const uint8_t *)(p + 0xC);
	uint32_t sys = MAC_REGS, seen = 0, last = 0, i = 0, k;
	uint8_t h[ITEM_HDR], b[4];

	os_memcpy((uint8_t *)MEASURE_ASKED, (const uint8_t *)(p + 4), 8);
	while (i < R16(MEASURE_ASKED + 2)) {
		os_memcpy(h, q, 6);
		q += 6;
		seen |= h[5];
		if (h[5] == 1) {
			uint32_t irq, t;

			os_memcpy(b, q, 4);
			q += 4;
			fill_rec(MEASURE_ASKED + TLV_REC_FIXED, h, 1, b);
			irq = os_cpsr_mask_d4(IRQ_OFF);
			t = R32(REG_TIME_BUSY) & 0x7FFFFFFF;
			R32(TIME_BUSY_TOTAL) = t + R32(TIME_BUSY_TOTAL);
			os_cpsr_mask_d4(irq);
			R32(MEASURE_START_BUSY) = R32(TIME_BUSY_TOTAL);
			R32(MEASURE_START) = R32(CLOCK_US);
			last = rec_half(b, 2);
		} else if (h[5] == 2) {
			os_memcpy(b, q, 4);
			q += 4;
			fill_rec(MEASURE_ASKED + TLV_REC_FIXED2, h, 2, b);
			last = rec_half(b, 2);
			R16(ENT_STATE) = 0;
			os_memset_lib((uint8_t *)(MEASURE_ASKED + TLV_CLEAR), 0x10, 0);
		} else if (h[5] == 4) {
			uint32_t rec = MEASURE_ASKED + TLV_REC_LIST, n;
			uint8_t *z;

			os_memcpy(b, q, 4);
			q += 4;
			R16(rec + REC_HALF) = rec_half(h, 2);
			R8(rec + REC_B4) = h[4];
			R8(rec + REC_TYPE) = 4;
			R8(rec + REC_B6) = b[0];
			R16(rec + REC_H8) = rec_half(b, 2);
			n = b[1];
			R8(rec + REC_B7) = n;
			R32(ENT_STATE + SC_COUNT) = n;
			if (n > 1)
				R32(ENT_STATE + SC_COUNT) = 0;
			else if (n == 1) {	/* a single address (the stock loop runs once) */
				os_copy6(q, (uint8_t *)(ENT_ADDRS));
				q += 6;
			}
			last = rec_half(b, 2);
			z = (uint8_t *)CLEAR_BASE;
			for (k = 0; k < CLEAR_GROUPS; k++) {
				z[0xE] = 0;
				z += CLEAR_STRIDE;
				z[0] = 0;
			}
			{
				uint32_t blk = R32(MEASURE_RING), w = R32(blk + RNG_START);

				R32(blk + RNG_WRITE) = w;
				R32(blk + RNG_READ) = w;
				if (R8(sys + SYS_FLAGS) & 8)
					R32(sys + SYS_FLAGS) = SYS_FLAGS_VAL;
				R32(blk + RNG_COUNT) = 0;
			}
			i = 0x100;
		}
		i = (i + 1) & 0xFFFF;
	}
	R32(MEASURE_WANTED) = seen;
	R32(MEASURE_TIME) = last << 10;
	R32(MEASURE_AT) = R32(sys + 0x600);
	return ENT_STATE + 0xC;
}

/* ------------------------------------------------------------------------------------------------------------------------ 0xD4803EBC */
int32_t os_memcmp_i8(const uint8_t *a, const uint8_t *b, uint32_t n);
uint32_t os_reg_field_set(uint32_t a, uint32_t m, uint32_t v);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_trace(uint32_t a, uint32_t b);

#define ST_LEVEL 0xAE		/* radio state record (RADIO_STATE + idx): signed byte, the level looked for */
#define ST_SLOT 0x21A		/* byte: index of the cache slot used */
#define BUSY_FLAG 0x4875Cu	/* word: nonzero = no cache */
#define CACHE 0xD480F758u	/* word count, then slots of 44 bytes: [0] level, [1] key, [4] result pointer, [8..0x2B] the 9 words of CAL */
#define CACHE_SLOTS 0x20
#define CAL_SLOT_BYTES 0x2C
#define CAL_BYTES 0x24
#define CAL_LOW 9
#define TRPC_STR 0xD4804590u	/* stock string "trpc" */
#define ENT_STRIDE 0x40		/* entries of a table: [0] level, [1] threshold, [2] byte, [2 + 2k..] halfwords, [0x38 + k] bytes */
#define ENT_BYTES 0x38
#define ENT_TABLES 9
#define LOW_TAB 0x250		/* the same entries of the lower table */
#define CHAIN_REG(c) (((c) + 1) << 8)

#define CALW(i) R32(BSS_BEGIN + 4 * (i))

static inline int32_t s8_at(uint32_t a)
{
	return (int8_t)R8(a);
}

/* eight halfwords of an entry (at ent + 2 * k2 + 2 and 12 bytes further, four times) into CAL[first ...] */
static inline void load_halves(uint32_t first, uint32_t e)
{
	uint32_t m;

	for (m = 0; m < 4; m++) {
		CALW(first + 2 * m) = R16(e + 6 + 12 * m);
		CALW(first + 2 * m + 1) = R16(e + 12 + 12 * m);
	}
}

/* lo + (((hi - lo) << 8) / span * mul + 0x80) >> 8, the ROM division being signed */
static inline int32_t mix(int32_t lo, int32_t hi, int32_t span, int32_t mul)
{
	int32_t t = (int32_t)((uint32_t)sdiv((int32_t)((uint32_t)(hi - lo) << 8), span) * (uint32_t)mul + 0x80);

	return lo + (t >> 8);
}

/* CAL[k] blended towards CAL[CAL_LOW + k] for the nine words */
static void blend(int32_t d, int32_t m)
{
	uint32_t k;

	for (k = 0; k < 9; k++)
		CALW(k) = mix(CALW(CAL_LOW + k), CALW(k), d, m);
}

/* the interpolation towards the previous entry: its values go to CAL[9 ..], CAL is blended towards them by (lvl - its level) / (this level - its level) and,
 * when its threshold is above this one's, the last word is recomputed from its byte.  prev and cur are the entries, r7 the key without its two top bits. */
static void toward_prev(uint32_t prev, uint32_t cur, int32_t lvl, uint32_t r7)
{
	int32_t pl = s8_at(prev), p1 = s8_at(prev + 1), c1 = s8_at(cur + 1);
	int32_t d = (int8_t)(R8(cur) - pl), m = (int8_t)(lvl - pl);
	uint32_t b;

	load_halves(CAL_LOW, prev + 2 * r7 + 2);
	b = R8(prev + r7 + ENT_BYTES);
	CALW(CAL_LOW + 8) = b;
	blend(d, m);
	if (p1 > c1)
		CALW(8) = b + 2 * (lvl - pl);
}

/* stock 0xD4803EBC: calibration lookup.  g = table block (the entries start at g + 0x10), key = the key byte, idx = offset of the radio record, flag = the
 * interpolation scale (0 = none).  Looks in the 32-slot cache first (unless BUSY_FLAG), else in the table for the level of the record, builds the 9 words
 * of CAL (blended with the neighbour when the level falls between two entries), caches them, writes them to the four chain registers and returns the
 * entry used (0 when the level is not in the table, or the result pointer of the cache slot hit). */
uint32_t os_cal_lookup(uint32_t g, uint32_t key, uint32_t idx, int32_t flag)
{
	uint32_t rec = RADIO_CFG + idx, r4, r7, e0, j, slot, c;
	int32_t lvl = (int8_t)R8(rec + ST_LEVEL), count, n, hit = 0, between = 0;

	if (R32(BUSY_FLAG) == 0) {
		count = R32(CACHE);
		for (j = 0; (int32_t)j < count; j++) {
			uint32_t e = CACHE + 4 + CAL_SLOT_BYTES * j;

			if (s8_at(e) == lvl && R8(e + 1) == key) {
				R8(rec + ST_SLOT) = j;
				return R32(e + 4);
			}
		}
	}
	r4 = g + 0x10;
	for (j = 0; j < ENT_TABLES; j++, r4 += ENT_STRIDE) {
		int32_t v = s8_at(r4);

		if (v == lvl) {
			hit = 1;
			break;
		}
		if (v > lvl) {
			between = j;
			if (R8(r4 - ENT_STRIDE + 2) == R8(r4 + 2)) {
				hit = 1;
				break;
			}
			if (lvl - s8_at(r4 - ENT_STRIDE) <= v - lvl)
				r4 -= ENT_STRIDE;
			else
				r4 += ENT_STRIDE;
		}
	}
	if (!hit)
		return 0;
	r7 = key & ~0xC0u;
	load_halves(0, r4 + 2 * r7 + 2);
	e0 = r4 + r7;
	CALW(8) = R8(e0 + ENT_BYTES);
	if (flag == 0) {
		if (between) {
			toward_prev(r4 - ENT_STRIDE, r4, lvl, r7);
			r4 -= ENT_STRIDE;
		}
	} else {
		int32_t span, mul;
		uint32_t k, lo = r4 - LOW_TAB;

		if (R32(CHAN_US_40) != 0) {
			span = 0x5A;
			mul = flag < 0xB ? 10 * (flag - 1) : (flag < 0x14 ? -0x69 : -0xB9) + 10 * flag;
		} else {
			span = u16le(g) - u16le(g - LOW_TAB);
			mul = flag - u16le(g - LOW_TAB);
		}
		for (k = 0; k < 8; k++) {
			int32_t p = u16le(lo + 6 * k + 2 * r7 + 8), q = u16le(r4 + 6 * k + 2 * r7 + 8);

			CALW(k) = mix(p, q, span, mul);
		}
		{
			int32_t p = R8(lo + r7 + ENT_BYTES), q = R8(e0 + ENT_BYTES);

			CALW(8) = mix(p, q, span, mul);
		}
		if (between) {
			toward_prev(lo - ENT_STRIDE, r4, lvl, r7);
			r4 -= ENT_STRIDE;
		}
	}
	if (R32(BUSY_FLAG) == 0) {
		count = R32(CACHE);
		for (j = 0; (int32_t)j < count; j++) {
			uint32_t e = CACHE + 4 + CAL_SLOT_BYTES * j;

			if (os_memcmp_i8((const uint8_t *)BSS_BEGIN, (const uint8_t *)(e + 8), CAL_BYTES) == 0 &&
			    ((key & 0xC0) == 0 || R8(e + 1) == key)) {
				R8(rec + ST_SLOT) = j;
				return R32(e + 4);
			}
			count = R32(CACHE);
		}
		count = R32(CACHE);
		if (count == CACHE_SLOTS) {
			R32(TRACE_CACHE_FULL) = 1;
			os_trace(TRPC_STR, 0);
			return 0;
		}
		n = count > 0 ? count : 0;	/* a negative count still fills the first slot */
		slot = CACHE + 4 + CAL_SLOT_BYTES * (uint32_t)n;
		R8(slot) = lvl;
		R8(slot + 1) = key;
		R32(slot + 4) = r4;
		os_memcpy((uint8_t *)(slot + 8), (const uint8_t *)BSS_BEGIN, CAL_BYTES);
		R8(rec + ST_SLOT) = n;
		c = R32(CACHE);
		R32(CACHE) = c + 1;
		r7 = c << 2;
	} else {
		r7 = 0;
	}
	/* the four chains: low bits / high bits of the first four words and of the next four */
	{
		uint32_t ch;

		os_reg_field_set(0x11, 0x30, 0x20);
		for (ch = 0; ch < 4; ch++) {
			uint32_t w = CALW(ch), v = CALW(4 + ch);

			os_reg_write((r7 + 3) | CHAIN_REG(ch), ((w << 4) & 0x30) | (R8(BSS_BEGIN + 0x10 + 4 * ch) & 3));
			os_reg_write((r7 + 2) | CHAIN_REG(ch), (int32_t)w >> 2);
			os_reg_write((r7 + 1) | CHAIN_REG(ch), (int32_t)v >> 2);
		}
		if (key & 0x80)
			CALW(8) = CALW(8) + 0xD;
		else if (key & 0x40)
			CALW(8) = CALW(8) + 5;
		os_reg_write(r7 | 0x500, CALW(8));
		os_reg_field_set(0x11, 0x30, 0);
	}
	return r4;
}

/* ------------------------------------------------------------------------------------------------------------------------ 0xD4804598 */
uint32_t os_radio_timer_mode(uint32_t unused, uint32_t f);

#define TAB_FLAG 0x8
#define TAB_STRIDE 0x250	/* channel record: halfword [0] = first channel of the record */
#define NUM_CHANNELS 0x16C
#define PWR_DEF 0x6FF88u	/* +0x18: below 5 selects band key 0 */
#define OFFSET_ENTRIES 0x1E
#define PWR_REG 0xBB		/* chain registers 0x1BB .. 0x4BB */
#define PWR_MASK 0x3F

/* the band key of channel ch: 0, 1, 2 or 0x41 / 0x81 (the high bits ask for an offset on the last word) */
static uint32_t band_key(uint32_t ch)
{
	static const struct {
		uint16_t end;
		uint8_t key;
	} bands[] = {
		{0x05, 0}, {0x30, 1}, {0x48, 2}, {0x51, 0x41}, {0x69, 1}, {0x81, 2}, {0x89, 1}, {0x91, 2}, {0xAF, 1}, {0xCD, 2},
		{0xEB, 0}, {0xF3, 0x81}, {0x111, 1}, {0x12F, 2}, {0x14D, 0}, {0x157, 1}, {0x161, 2},
	};
	uint32_t i;

	for (i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (ch < bands[i].end)
			return bands[i].key;
	return 0;
}

/* write the four chain power registers with the bytes 3..6 of the record r plus the offsets of the entry o (0 = none) */
static inline void write_power(const uint8_t *r, const uint8_t *o)
{
	uint32_t c;

	for (c = 0; c < 4; c++)
		os_reg_write(((c + 1) << 8) | PWR_REG, (r[3 + c] + (o ? o[1 + c] : 0)) & PWR_MASK);
}

/* stock 0xD4804598: load the calibration for channel ch.  Looks the channel up in the table of channel records (the first one whose first channel is
 * not below ch; an inexact one asks for interpolation, flag = ch), then runs the lookup 0xD4803EBC: once with the band key chosen from the mode when the
 * lookup cache is busy, else for the current channel and for every calibrated channel (the walk stops early after the first, or the sixth, channel by
 * the state byte).  Finally writes the four power registers (plus the per-channel offsets when the flag byte is clear) and sets the timer mode.
 * Returns the timer mode result, or the number of records when the channel is above all of them. */
uint32_t os_chan_cal(uint32_t ch)
{
	uint32_t i, g, flag = 0, r, c;
	uint32_t count = R32(PROF_TABLE_COUNT);
	uint8_t *rec;

	R32(TRACE_CACHE_FULL) = 0;
	g = R32(PROF_TABLE);
	for (i = 0; i < count; i++, g += TAB_STRIDE) {
		uint32_t first = R8(g) | R8(g + 1) << 8;

		if (first == ch)
			break;
		if (first > ch) {
			flag = ch;
			break;
		}
	}
	if (i >= count)
		return i;
	if (R32(BUSY_FLAG) != 0) {
		uint32_t key;

		if (R16(CFG_BAND) == 2 && (int32_t)R32(PWR_DEF + 0x18) < 5)
			key = 0;
		else if (R32(CUR_WIDTH) == 1)
			key = 2;
		else
			key = R32(CUR_WIDTH) == 4 ? 0 : 1;
		r = os_cal_lookup(g, key, 0, flag);
	} else {
		R32(CACHE) = 0;
		r = os_cal_lookup(g, band_key(R16(CAL_CHANNEL)), 0x16B, flag);
		for (c = 0; c < NUM_CHANNELS; c++) {
			uint32_t v;

			if (s8_at(CAL_PER_CHANNEL + c) == -0x63)
				continue;
			v = os_cal_lookup(g, band_key(c), c, flag);
			if (R8(CFG_OFFCHAN) != 0)
				continue;
			if (R16(CFG_BAND) == 2) {
				if (c == 0)
					r = v;	/* the walk goes on with channel 1 */
			} else if (c == 5) {
				r = v;		/* the walk goes on with channel 6 */
			}
		}
	}
	rec = (uint8_t *)r;
	if (R32(PROFILE_STATE + TAB_FLAG) == 0) {
		const uint8_t *o = (const uint8_t *)CHAN_LINES;
		uint32_t k;

		for (k = 0; k < OFFSET_ENTRIES; k += 2) {
			if (o[5 * k] == ch)
				break;
			if (o[5 * (k + 1)] == ch) {
				k++;
				break;
			}
		}
		write_power(rec, o + 5 * k);
	} else {
		write_power(rec, 0);
	}
	return os_radio_timer_mode(DEV_STATE, R8(PROFILE_STATE + TAB_FLAG));
}

/* ------------------------------------------------------------------------------------------------------------------------ 0xD480606C */
uint32_t os_region_read(uint32_t p);
void os_log_push(uint32_t a, uint32_t b);

#define CR_DONE 0x8000
#define CR_ARG 0x10
#define CMD_REGION 0x1203	/* read a region */
#define CMD_DEBUG 0x1204	/* debug request */
#define CMD_MAXLEN 0x818
#define ST_OK 0
#define ST_FAIL 1
#define ST_BAD 0xA
#define MARKER_MASK 0xFFFFFFFC
#define MARKER 0xFEEDB0B0u
#define HW_PASSES 100
#define SPIN_LOG 0xC0000FD4u	/* two words cleared */
#define PEND_IDX 0x44994u
#define PASS_CTR 0x7F600u

/* stock 0xD480606C: command pump.  Without a command record (word REG_HOST_COMMAND zero) it returns at once (the stock leaves r0 as it came in: returned as is).
 * Otherwise it never returns: it clears four words after the record pointer and the interrupt words (saved at PUMP_IRQ_MASK / PUMP_RX_CTRL), ages the pending timer entry,
 * logs, arms the command unit, and then forever polls its reply bit and answers the command record: a payload of 0 or more than 0x818 bytes, or an unknown code,
 * gives status 0xA; codes 0x1203 and 0x1204 call the region reader or the debug service, which answer 0 on success (1 = fail); the record is then flagged
 * answered (bit 15 of its code) and is not answered again. */
uint32_t os_cmd_pump(uint32_t r0)
{
	uint32_t cr = R32(REG_HOST_COMMAND), t, pass, n;

	if (cr == 0)
		return r0;
	R32(HOST_REGS + 0x3C) = 0;
	R32(HOST_REGS + 0x34) = 0;
	R32(HOST_REGS + 0x30) = 0;
	R32(REG_HOST_CAUSE) = 0;
	R32(SPIN_LOG) = 0;
	R32(SPIN_LOG + 4) = 0;
	t = R32(REG_IRQ_MASK_A);
	R32(PUMP_IRQ_MASK) = t;
	R32(REG_IRQ_MASK_A) = 0;
	t = R32(REG_RX_CTRL);
	R32(PUMP_RX_CTRL) = t;
	R32(REG_RX_CTRL) = 0;
	R32(PASS_CTR) = R32(PASS_CTR) + 1;
	{
		uint32_t pend = R32(MEMORY_MAP);

		if (pend != 0) {
			uint32_t cnt = R8(pend + MML_COUNT), i;

			if (cnt != 0 && cnt <= 0x14 && (i = R32(PEND_IDX)) != 0 && (int32_t)i < (int32_t)cnt) {
				uint32_t e = pend + 8 * i, lim, v;

				R32(PEND_IDX) = 0;
				lim = R32(POOL_0_LEFT);
				v = R32(e + MML_BYTES);
				if (v > lim)
					R32(e + MML_BYTES) = v - lim;
			}
		}
	}
	if (R32(TASK_TRACE) != 0)
		os_log_push(R32(TASK_TRACE), 0x420);
	R32(REG_TIMER_CTRL) = 0;
	R32(REG_TIMER_CAUSE) = 0;
	R32(REG_TIMER_MATCH_1) = 0x44D;
	R32(REG_TIMER_MASK) = 2;
	R32(REG_TIMER_CTRL) = 0xB0;
	for (;;) {
		R32(COUNT_PUMP) = R32(COUNT_PUMP) + 1;
		for (pass = 0; pass < HW_PASSES; pass++) {
			uint32_t len, code;

			if (!(R32(REG_TIMER_CAUSE) & 2))
				for (n = 0; ; n++) {
					if (!(n << 20))
						R32(COUNT_PUMP_WAITS) = R32(COUNT_PUMP_WAITS) + 1;
					if (R32(REG_TIMER_CAUSE) & 2)
						break;
				}
			R32(REG_TIMER_CAUSE) = 0;
			len = R8(cr + HCH_LENGTH) | R8(cr + HCH_LENGTH + 1) << 8;
			code = R8(cr + HCH_CODE) | R8(cr + HCH_CODE + 1) << 8;
			if (len == 0) {
				R8(cr + HCH_RESULT) = ST_BAD;
				R8(cr + HCH_RESULT + 1) = 0;
			} else if (!(code & CR_DONE)) {
				if (len > CMD_MAXLEN) {
					R8(cr + HCH_RESULT) = ST_BAD;
					R8(cr + HCH_RESULT + 1) = 0;
				} else if ((code & ~CR_DONE) == CMD_REGION || (code & ~CR_DONE) == CMD_DEBUG) {
					uint32_t ok;

					if ((code & ~CR_DONE) == CMD_REGION)
						ok = os_region_read(cr + HCH_DATA) == 1;
					else
						ok = (R32(cr + CR_ARG) & MARKER_MASK) == MARKER || os_dbg_access(cr + HCH_DATA) == 1;
					R8(cr + HCH_RESULT) = ok ? ST_OK : ST_FAIL;
					R8(cr + HCH_RESULT + 1) = 0;
				} else {
					R8(cr + HCH_RESULT) = ST_BAD;
					R8(cr + HCH_RESULT + 1) = 0;
				}
			}
			code = R8(cr + HCH_CODE + 1) << 8 | R8(cr + HCH_CODE) | CR_DONE;
			R8(cr + HCH_CODE) = code;
			R8(cr + HCH_CODE + 1) = code >> 8;
			cr = R32(REG_HOST_COMMAND);
		}
	}
}
