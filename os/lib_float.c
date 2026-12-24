/* lib_float.c - single precision arithmetic, without a floating point unit */
#include "map.h"
#include "firmware.h"

/* ---- the soft-float add and the int / unsigned to float conversions */

/* ------------------------------------------------------------------ 0xD480A77A */
/* stock 0xD480A77A (Thumb): binary32 add a + b (a subtraction goes through 0xD480A81E, which flips the sign of b and branches here).  The operand
 * of larger magnitude is taken as a; a zero smaller operand gives a unchanged; an exponent gap of 32 or more gives a with a one-sided guard word
 * (+-1); else the significand of b (hidden bit set, negated when the signs differ) is shifted right by the gap (the bits shifted out, the guard
 * word, kept in a register shift of 32 - gap) and added to a.  When the sign / exponent field changed (carry, or cancellation) the result is
 * renormalised (same sign: one place right; different signs: a gap of 2 or more one place left, else the full normaliser); then rounded. */
uint32_t os_fadd(uint32_t a, uint32_t b)
{
	uint32_t sd = (a ^ b) >> 31, t, ea, eb, d, m, g, r3;

	if ((a << 1) < (b << 1)) {
		t = a;
		a = b;
		b = t;
	}
	if ((b << 1) == 0)
		return a;
	r3 = a >> 23;
	eb = (b >> 23) & 0xFF;
	ea = r3 & 0xFF;
	d = ea - eb;
	if ((int32_t)d >= 0x20) {
		g = 0 - sd;
		a -= sd;
		g = 1 + (g << 1);
		return fl_round(a, g);
	}
	m = (b & 0x7FFFFF) | 0x800000;
	if (sd)
		m = 0 - m;
	g = d ? m << (32 - d) : 0;
	m = (uint32_t)((int32_t)m >> d);
	a += m;
	if (r3 != a >> 23) {
		if (sd) {
			a -= r3 << 23;
			if ((int32_t)d <= 1) {
				uint32_t s = (r3 << 23) & 0x80000000u;

				return fl_norm(a + 0x800000, g, s, r3 & 0xFF);
			}
			a = (a << 1) + (r3 << 23);
			a |= g >> 31;
			g <<= 1;
		} else {
			g >>= 1;
			g |= a << 31;
			a -= r3 << 23;
			a += 0x800000;
			a >>= 1;
			a += r3 << 23;
		}
	}
	return fl_round(a, g);
}

/* ------------------------------------------------------------------ 0xD480AB76, 0xD480AB88 */
/* stock 0xD480AB76 (Thumb): int32 x to binary32: |x| (x ^ sign + sign) with the sign in bit 31 and the exponent base 0x96, through the
 * normaliser. */
uint32_t os_i2f(uint32_t x)
{
	uint32_t s = x >> 31;

	x = (x ^ (uint32_t)((int32_t)x >> 31)) + s;
	return fl_norm(x, 0, s << 31, 0x96);
}

/* stock 0xD480AB88 (Thumb): uint32 x to binary32: the normaliser with sign 0 and the exponent base 0x96. */
uint32_t os_u2f(uint32_t x)
{
	return fl_norm(x, 0, 0, 0x96);
}

/* ------------------------------------------------------------------ 0xD480A896 */
/* stock 0xD480A896 (Thumb): binary32 divide a / b: a zero operand (either) gives 0 (no sign); the exponent is ea - eb + 0x7D, +1 when
 * the dividend significand (hidden bit set) is not below the divisor's, else the dividend is doubled; a negative exponent gives 0; then a
 * restoring division builds the 24 quotient bits (bit 23 down to 0), the remainder (doubled by the loop) gives the guard word: 0 when exact,
 * 0x80000000 when exactly half the divisor, 1 when below half, 0xFFFFFFFE when above; exponent and sign are added and the result rounded. */
uint32_t os_fdiv(uint32_t a, uint32_t b)
{
	uint32_t sign = (a ^ b) & 0x80000000u, ma, mb, e, q = 0, bit, g;

	if ((a & 0x7FFFFFFFu) == 0 || (b & 0x7FFFFFFFu) == 0)
		return 0;
	ma = (a & 0x7FFFFF) | 0x800000;
	mb = (b & 0x7FFFFF) | 0x800000;
	e = ((a >> 23) & 0xFF) - ((b >> 23) & 0xFF) + 0x7D;
	if (ma < mb)
		ma <<= 1;
	else
		e += 1;
	if ((int32_t)e < 0)
		return 0;
	for (bit = 0x800000; bit; bit >>= 1) {
		if (ma >= mb) {
			ma -= mb;
			q |= bit;
		}
		ma <<= 1;
	}
	if (ma == 0)
		g = 0;
	else if (ma == mb)
		g = 0x80000000u;
	else if (ma < mb)
		g = 1;
	else
		g = 0xFFFFFFFEu;
	return fl_round(q + (e << 23) + sign, g);
}

/* ------------------------------------------------------------------ 0xD480ACDC */
/* stock 0xD480ACDC (Thumb): double (lo, hi) to binary32: zero magnitude gives 0; exponent = e - 0x380, not above 0 gives 0 (no denormal
 * handling); the 23 top fraction bits form the significand (sign added, exponent in place) and the 29 bits below (lo << 3, as a guard word whose
 * top bits are the ones that fall off) round it. */
uint32_t os_d2f(uint32_t lo, uint32_t hi)
{
	uint32_t sign = hi & 0x80000000u, e, m;

	hi &= 0x7FFFFFFFu;
	if ((lo | hi) == 0)
		return 0;
	e = (hi >> 20) - 0x380;
	hi &= 0xFFFFF;
	if ((int32_t)e <= 0)
		return 0;
	m = (lo >> 29) | (hi << 3);
	return fl_round(m + sign + (e << 23), lo << 3);
}

/* ---- the float to int / unsigned / double conversions. The binary32 / binary64 values are plain words (soft float, no FPU): the code works on the
 * bit patterns */

/* ARM register shifts: the amount is the low byte of the register, 32 or more gives 0 */
static inline __attribute__((always_inline)) uint32_t lslr(uint32_t x, uint32_t s)
{
	s &= 0xFF;
	return s >= 32 ? 0 : x << s;
}

static inline __attribute__((always_inline)) uint32_t lsrr(uint32_t x, uint32_t s)
{
	s &= 0xFF;
	return s >= 32 ? 0 : x >> s;
}

/* ------------------------------------------------------------------ 0xD480ABCE */
/* stock 0xD480ABCE (Thumb): float x to int32, truncated: m = the 24-bit significand, e = the biased exponent byte; e < 0x7F gives 0, e > 0x96
 * shifts m left by e - 0x96 (register shift: 32 or more gives 0), else right by 0x96 - e; negated when the sign bit is set.  No NaN / overflow
 * handling (the result is whatever the shifts give). */
uint32_t os_f2i(uint32_t x)
{
	uint32_t sign = x & 0x80000000u, e, m;

	x &= 0x7FFFFFFFu;
	e = x >> 23;
	m = (x & 0x7FFFFF) | 0x800000;
	if ((int32_t)e < 0x7F)
		return 0;
	if ((int32_t)e > 0x96)
		m = lslr(m, e - 0x96);
	else
		m = lsrr(m, 0x96 - e);
	return sign ? -m : m;
}

/* ------------------------------------------------------------------ 0xD480AC00 */
/* stock 0xD480AC00 (Thumb): float x to uint32 (the sign bit is ignored): as os_f2i without the negation. */
uint32_t os_f2u(uint32_t x)
{
	uint32_t e, m;

	x &= 0x7FFFFFFFu;
	e = x >> 23;
	m = (x & 0x7FFFFF) | 0x800000;
	if ((int32_t)e < 0x7F)
		return 0;
	if ((int32_t)e > 0x96)
		m = lslr(m, e - 0x96);
	else
		m = lsrr(m, 0x96 - e);
	return m;
}

/* ------------------------------------------------------------------ 0xD480AC66 */
/* stock 0xD480AC66 (Thumb, 2-aligned): float x to double (r0 = low word, r1 = high word): 0 (either sign) gives 0:0; else the exponent + 0x380
 * and the 23 fraction bits shifted into the 52-bit field, the sign bit kept.  No NaN / Inf / denormal handling. */
uint64_t os_f2d(uint32_t x)
{
	uint32_t sign = x & 0x80000000u, a = x & 0x7FFFFFFFu, lo, hi;

	if (a == 0)
		return 0;
	hi = sign | (((a >> 23) + 0x380) << 20);
	a &= 0x7FFFFF;
	lo = a << 29;
	hi |= a >> 3;
	return ((uint64_t)hi << 32) | lo;
}

/* ---- the soft-float multiply and the double to int conversion (which calls the open 64-bit shift) */

/* ------------------------------------------------------------------ 0xD480A82A */
/* stock 0xD480A82A (Thumb, 2-aligned): binary32 multiply a * b, round to nearest even, exponent underflow gives +-0 (sign kept), a zero
 * operand gives +0.  x = a << 1, y = b << 1 drop the sign; the product of the two 24-bit significands is kept as hi:lo (umull), folded to 32 bits
 * with a sticky bit, normalised by one position when its top bit is clear, the exponent byte added, then rounded.  No NaN / Inf / overflow
 * handling. */
uint32_t os_fmul(uint32_t a, uint32_t b)
{
	uint32_t x = a << 1, y = b << 1, sign = (a ^ b) & 0x80000000u, e, ma, mb, lo, r, low8;
	uint64_t p;

	if (x == 0)
		return 0;
	if (y == 0)
		return 0;
	e = (x >> 24) + (y >> 24);
	ma = ((x >> 1) & 0x7FFFFF) | 0x800000;
	mb = ((y >> 1) & 0x7FFFFF) | 0x800000;
	e -= 0x7F;
	p = (uint64_t)ma * mb;
	lo = (uint32_t)p;
	r = (uint32_t)(p >> 32) << 16;
	if ((lo << 16) != 0)
		r += 1;
	r |= lo >> 16;
	if ((int32_t)r >= 0) {
		r <<= 1;
		e -= 1;
	}
	low8 = r & 0xFF;
	r = (e << 24) + (r >> 7);
	r += 1;
	r >>= 1;
	if (low8 == 0x80)
		r &= ~1u;
	if ((int32_t)e < 0)
		r = 0;
	return r | sign;
}

/* ------------------------------------------------------------------ 0xD480AC28 */
/* stock 0xD480AC28 (Thumb): double (lo, hi) to int32, truncated: e = the 11-bit exponent, m = the 21-bit significand of the high word; e < 0x3FF
 * gives 0; e > 0x433 shifts lo left by e - 0x433 (register shift); else the 64-bit value m:lo is shifted right by 0x433 - e through the open
 * 64-bit shift and its low word is taken; negated when the sign bit is set. */
uint32_t os_double_to_int(uint32_t lo, uint32_t hi)
{
	uint32_t sign = hi & 0x80000000u, e = (hi >> 20) & 0x7FF, m = (hi & 0xFFFFF) | 0x100000, r;

	if ((int32_t)e < 0x3FF)
		return 0;
	if ((int32_t)e > 0x433) {
		uint32_t s = (e - 0x433) & 0xFF;

		r = s >= 32 ? 0 : lo << s;
	} else {
		r = (uint32_t)os_lsr64(lo, m, 0x433 - e);
	}
	return sign ? -r : r;
}
