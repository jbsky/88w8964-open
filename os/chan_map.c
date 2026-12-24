/* chan_map.c - channel numbers, their codes, widths and maps */
#include "map.h"
#include "firmware.h"
#include "access.h"

/* stock 0xEF1C: index of the first entry of the halfword table at CODE_TABLE (25 entries) equal to
 * c (sign extended); 0x1A when absent.  a == 0 && b < 5 selects the fixed index 0x1E. */
uint32_t os_code_find(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t i;

	if (a == 0 && b < 5)
		return 0x1E;
	for (i = 0; i < 0x19; i++) {
		if ((uint32_t)(int32_t)(int16_t)R16(CODE_TABLE + 2 * i) == c)
			return i;
	}
	return 0x1A;
}

/* stock 0xEF60: map a request (a, b, d) and the code c to a status, storing a result byte in *q
 * (q is the fifth argument, on the stack).  d > 5 -> 4; a == 0 selects fixed codes 0x1E / 0x1F
 * (b < 5) or 0x1B..0x1D (5 <= b <= 0xD, d = 1, 4, 5) or status 1 (b > 0xD); otherwise the index
 * of c in the halfword table at CODE_TABLE (0x1A when absent) is stored.  Returns the status. */
uint32_t os_code_map_status(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint8_t *q)
{
	volatile uint8_t *o = q;
	uint32_t i;

	if (d > 5)
		return 4;
	if (a == 0) {
		if (b < 5) {
			if (d == 1) {
				*o = 0x1F;
				return 0;
			}
			if (d == 0) {
				*o = 0x1E;
				return 0;
			}
			return 2;
		}
		if (b > 0xD)
			return 1;
		if (d == 1) {
			*o = 0x1B;
			return 0;
		}
		if (d == 4) {
			*o = 0x1C;
			return 0;
		}
		if (d == 5) {
			*o = 0x1D;
			return 0;
		}
	}
	for (i = 0; i < 0x19; i++) {
		if ((uint32_t)(int32_t)(int16_t)R16(CODE_TABLE + 2 * i) == c)
			break;
	}
	*o = i < 0x19 ? i : 0x1A;
	return 0;
}

/* stock 0xD4800864 (D48 image): map the code x: 0 and 1 stay, 4 -> 2, 5 -> 3, anything else 0xFF. */
uint32_t os_code_map_width(uint32_t x)
{
	if (x == 0 || x == 1)
		return x;
	if (x == 4)
		return 2;
	return x == 5 ? 3 : 0xFF;
}

/* stock 0x3D3A0: the index of the channel x in the tables that hold one entry for each channel: 0 to 13 for the 2.4 GHz ones, then the 5 GHz ones up to 53. An unknown
 * number gives 14 (the channel 36), and 0 below 15. */
uint32_t os_chan_idx(int32_t x)
{
	/* channels from .. to, 1 << shift apart; index of the first one */
	static const struct {
		uint8_t from, to, shift, index;
	} runs[] = {
		{36, 48, 1, 14}, {52, 64, 2, 21}, {100, 144, 2, 25}, {149, 181, 2, 37}, {183, 185, 0, 46}, {187, 189, 0, 49}, {192, 196, 2, 52}, {1, 14, 0, 0},
	};
	uint32_t u = (uint32_t)x, i, d;

	for (i = 0; i < sizeof runs / sizeof *runs; i++) {
		d = u - runs[i].from;
		if (d <= (uint32_t)(runs[i].to - runs[i].from) && (d & ((1u << runs[i].shift) - 1)) == 0)
			return runs[i].index + (d >> runs[i].shift);
	}
	return u <= 14 ? 0 : 14;
}

/* ------------------------------------------------------------------ 0x837C */
/* stock 0x837C: the number that names the channel x in the tables of the radio.
 * - a = 0, 2.4 GHz: m = 0 (20 MHz) x - 1; else the centre of the 40 MHz, above x (f = 1) or below
 * - else, 5 GHz: the centre of its block of 40 (m = 1), 80 (4) or 160 MHz (5), as os_chan_map_code, but any number from 36 on that is a multiple of 4 has one;
 *   the channels 169 to 177 have their own pairs. A number without a block: the centre 54, 58 or 50. Any other m: x. */
uint32_t os_chan_map_index(int32_t x, uint32_t a, uint32_t m, uint32_t f)
{
	uint32_t u = (uint32_t)x;

	if (a == 0) {
		if (m == 0)
			return u - 1;
		if (f == 1)
			return u < 10 ? u + 1 : 10;
		return u >= 5 ? u - 3 : 2;
	}
	switch (m) {
	case 1:
		if (chan_from_to(u, 169, 177))
			return u == 177 ? 175 : 171;
		return chan_from_to(u, 36, 144) || chan_from_to(u, 149, 165) || chan_from_to(u, 184, 196) ? chan_centre(u, 8) : 54;
	case 4:
		return chan_from_to(u, 36, 144) || chan_from_to(u, 149, 177) ? chan_centre(u, 16) : 58;
	case 5:
		return chan_from_to(u, 36, 128) || chan_from_to(u, 149, 177) ? chan_centre(u, 32) : 50;
	default:
		return u;
	}
}

/* ---- the channel phase interpolation 0x12E64 */

uint32_t os_rate_base(uint32_t a, uint32_t b);
uint32_t os_code_map_width(uint32_t x);
uint32_t os_chan_rescale3(uint32_t i, const uint8_t *p, uint32_t q);
uint32_t os_phase_sets(uint32_t rec, uint8_t *out, uint32_t map);

#define REF_CHAN  0x13208	/* stock literal pool: reference channel of each record (8 bytes) */
#define REF_SPAN  0x13210	/* stock literal pool: span in channels of each record (8 bytes) */

/* byte k of one of the two eight-byte stock tables; the stock indexes its stack copy of them without a bound, the C reads 0 past the end */
static inline uint32_t tab8(uint32_t tab, uint32_t k)
{
	return k < 8 ? R8(tab + k) : 0;
}

static inline void put4(uint32_t out, const uint8_t *s)
{
	R8(out) = s[0];
	R8(out + 1) = s[1];
	R8(out + 2) = s[2];
	R8(out + 3) = s[3];
}

/* stock 0x12E64 (dev, out): the four phase bytes for the current channel dev[0x138].  The record rec = os_rec_find(band, channel) selects a
 * reference channel REF_CHAN[rec]; the phases are those of the reference when it is the current channel (bytes copied to out, result 1),
 * else the 9-bit phases (os_chan_rescale: degrees, signed) of the two sets of the record are interpolated linearly in the channel rate
 * distance, the span REF_SPAN[rec] being the interval they cover.  Records 3 and 6 first try their own set with the plain copy and keep it as the
 * start value (fixed = 1); the interpolation then runs on record 4.  out[0] = bit j set when the phase j reaches 0x100 after the wrap,
 * out[1..3] = the three phases (low byte).  Returns 1 (0 when the record sets are not available, never in stock). */
uint32_t os_phase_interp(uint32_t dev, uint32_t out)
{
	uint8_t first[8], sets[8];
	uint16_t start[3][2] = {{0, 0}, {0, 0}, {0, 0}};
	uint16_t m[3][2] = {{0, 0}, {0, 0}, {0, 0}};
	uint16_t res[3];
	uint32_t rec, sel, map, fixed = 0, mask = 0, j, lo, hi;
	uint32_t rate;
	uint32_t fdiff, fspan;

	rec = os_rec_find_freq(R32(dev + DEV_BAND), R8(dev + DEV_CHANNEL_SET), 0);
	map = os_code_map_width(0);
	sel = rec;
	if (rec == 3 || rec == 6) {
		if (!os_phase_sets(rec, first, map))
			return 0;
		fixed = 1;
		sel = 4;
		if (R32(dev + DEV_CHANNEL_SET) == tab8(REF_CHAN, rec)) {
			put4(out, first);
			return 1;
		}
		os_chan_rescale3(0, first, (uint32_t)(uintptr_t)start);
	}
	if (!os_phase_sets(sel, sets, map))
		return 0;
	if (R32(dev + DEV_CHANNEL_SET) == tab8(REF_CHAN, sel)) {
		put4(out, sets);
		return 1;
	}
	os_chan_rescale3(0, sets, (uint32_t)(uintptr_t)m);
	os_chan_rescale3(1, sets + 4, (uint32_t)(uintptr_t)m);

	/* distance of the current channel from the record's reference channel, in rate base units, and the span of the record */
	rate = os_rate_base(R32(dev + DEV_BAND), tab8(REF_CHAN, rec));
	rate = os_rate_base(R32(dev + DEV_BAND), R8(dev + DEV_CHANNEL_SET)) - rate;
	fdiff = os_i2f(rate);
	fspan = os_u2f(tab8(REF_SPAN, sel));

	for (j = 0; j < 3; j++) {
		int32_t v, w, x;
		uint32_t f;

		lo = (uint32_t)(int16_t)m[j][0];
		hi = (uint32_t)(int16_t)m[j][1];
		if ((int32_t)hi > (int32_t)lo) {
			m[j][1] = (uint16_t)(hi - 0x168);
			hi = (uint32_t)(int16_t)m[j][1];
		}
		/* phase at the current channel = start - (hi to lo distance) * rate distance / span */
		f = os_fmul(fdiff, os_fdiv(os_i2f(lo - hi), fspan));
		v = (int16_t)os_f2i(os_fadd(os_i2f(fixed ? (uint32_t)(int16_t)start[j][0] : lo), f ^ 0x80000000u));
		if (v > 0xB4)
			v = (int16_t)(v - 0x168);
		if (v < -0xB4)
			v = (int16_t)(v + 0x168);
		/* degrees to 9-bit units: v * 256 / 180, rounded toward zero */
		x = v << 8;
		w = x + (int32_t)(((int64_t)(int32_t)0xB60B60B7 * x) >> 32);
		w = (int16_t)((w >> 7) - (w >> 31));
		if (w < 0)
			w = (int16_t)(w + 0x200);
		if (w >= 0x100)
			mask |= 1u << j;
		res[j] = (uint16_t)w;
	}
	R8(out) = mask;
	R8(out + 1) = res[0];
	R8(out + 2) = res[1];
	R8(out + 3) = res[2];
	return 1;
}

/* stock 0x12D9C: rescale three signed 9-bit channels: for k = 0..2 the halfword at q + 4k + 2i is
 * set to byte p[1 + k] plus bit k of byte p[0] as bit 8, wrapped to 9 bits signed, then scaled by
 * 180 / 256 (rounded toward zero).  Leaves r0 (i) alone. */
uint32_t os_chan_rescale3(uint32_t i, const uint8_t *p, uint32_t q)
{
	uint32_t k;

	for (k = 0; k < 3; k++) {
		uint32_t h = q + 4 * k + 2 * i;
		int32_t v;

		R16(h) = *(volatile const uint8_t *)(p + 1 + k);
		v = (int16_t)(R16(h) + (((*(volatile const uint8_t *)p >> k) & 1u) << 8));
		R16(h) = (uint16_t)v;
		if (v >= 0x100) {
			v -= 0x200;
			R16(h) = (uint16_t)v;
		}
		v = (int16_t)R16(h) * 0xB4;
		v += (uint32_t)(v >> 31) >> 24;
		R16(h) = (uint16_t)(v >> 8);
	}
	return i;
}
