/* lib_double.c - double precision arithmetic, without a floating point unit */
#include "map.h"
#include "firmware.h"

/* ---- the double add */

/* ------------------------------------------------------------------ 0xD480A916 */
/* stock 0xD480A916 (Thumb): double add A + B (lo, hi pairs; a subtraction goes through 0xD480AA58, which flips the sign of B and branches here).
 * The operand of larger 64-bit magnitude (sign bit dropped) is taken as the first; a zero smaller one gives the first unchanged.  An exponent
 * gap d of 0x40 or more gives the first minus / plus 1 (by the sign difference sd) with the guard pair +-1.  Else the smaller significand
 * (hidden bit set, negated when the signs differ) is shifted right by d (arithmetic) and added, the bits shifted out are the guard pair; when
 * the sign / exponent field of the sum changed it is renormalised (same sign: one place right; different signs: a gap of 2 or more one place
 * left, else the whole normaliser os_dnorm); then rounded by the 64-bit round. */
uint64_t os_dadd(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi)
{
	uint32_t sd = (ahi ^ bhi) >> 31, r8 = alo, r4 = ahi, r2 = blo, r3 = bhi, r7, d, eb, e1, sl, fp, r5, r6, r0, r1, t;
	uint64_t x;

	if ((((uint64_t)(ahi & 0x7FFFFFFFu) << 32) | alo) < (((uint64_t)(bhi & 0x7FFFFFFFu) << 32) | blo)) {
		r8 = blo;
		r4 = bhi;
		r2 = alo;
		r3 = ahi;
	}
	if (((r3 & 0x7FFFFFFFu) | r2) == 0)
		return ((uint64_t)r4 << 32) | r8;
	r7 = r4 >> 20;
	e1 = (r3 >> 20) & 0x7FF;
	eb = r7 & 0x7FF;
	d = eb - e1;
	if ((int32_t)d >= 0x40) {
		return fl_round64(r8 - sd, r4 - (r8 < sd), sd ? 0xFFFFFFFFu : 1, sd ? 0xFFFFFFFFu : 0);
	}
	sl = r2;
	fp = (r3 & 0xFFFFF) | 0x100000;
	if (sd) {
		sl = 0 - r2;
		fp = 0 - fp - (r2 != 0);
	}
	x = os_lsl64(sl, fp, 0x40 - d);
	r6 = (uint32_t)x;
	r5 = (uint32_t)(x >> 32);
	x = os_asr64(sl, fp, d) + (((uint64_t)r4 << 32) | r8);
	r0 = (uint32_t)x;
	r1 = (uint32_t)(x >> 32);
	if (r7 != r1 >> 20) {
		t = r7 << 20;
		if (sd) {
			if ((int32_t)d <= 1)
				return os_dnorm(r0, r1 - t + 0x100000, r6, r5, 0, t & 0x80000000u, eb);
			x = ((uint64_t)(r1 - t + 0x100000) << 32 | r0) << 1;
			r0 = (uint32_t)x | (r5 >> 31);
			r1 = (t - 0x200000) + (uint32_t)(x >> 32);
			r5 = (r5 << 1) | (r6 >> 31);
			r6 <<= 1;
		} else {
			r6 = ((r5 & 1) << 31) | (r6 >> 1);
			r5 = (r5 >> 1) | (r0 << 31);
			r1 = r1 - t + 0x100000;
			r0 = ((r1 & 1) << 31) | (r0 >> 1);
			r1 = (r1 >> 1) + t;
		}
	}
	return fl_round64(r0, r1, r6, r5);
}

/* ---- Thumb functions of the D48 library rewritten for ARM: the flag-returning double comparisons 0xD480AC8C / 0xD480ACB4. * The stock functions
 * return their result in the CPSR flags (armcc __aeabi_cdcmp style), which C cannot express. The one exception to the no inline asm rule: a naked
 * ARM shim per function saves what the stock preserves (r4, r5; r6 only keeps the stack 8-aligned), calls the plain C function that returns the two
 * words the stock compares last, sets the flags with `cmp r0, r1` and restores without touching them */

/* the order key of a double bit pattern (sign / magnitude): a non negative value (high word >= 0 signed) becomes CORE_REGS00000000 - v, a negative one stays */
static inline uint64_t dkey(uint32_t lo, uint32_t hi)
{
	uint64_t v = ((uint64_t)hi << 32) | lo;

	if ((int32_t)hi >= 0)
		v = 0x8000000000000000ull - v;
	return v;
}

/* 0xD480AC8C: with a = r1:r0, b = r3:r2 the stock ends on `cmp r3, r1 ; it eq ; cmpeq r2, r0` (b against a): the words compared, x in r0, y in r1 */
uint64_t os_dcmp_reversed_key(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi)
{
	uint64_t a = dkey(alo, ahi), b = dkey(blo, bhi);
	uint32_t x, y;

	if ((uint32_t)(b >> 32) != (uint32_t)(a >> 32)) {
		x = b >> 32;
		y = a >> 32;
	} else {
		x = (uint32_t)b;
		y = (uint32_t)a;
	}
	return ((uint64_t)y << 32) | x;
}

/* 0xD480ACB4: the same with the operands the other way round (`cmp r1, r3 ; it eq ; cmpeq r0, r2`, a against b) */
uint64_t os_dcmp_direct_key(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi)
{
	uint64_t a = dkey(alo, ahi), b = dkey(blo, bhi);
	uint32_t x, y;

	if ((uint32_t)(b >> 32) != (uint32_t)(a >> 32)) {
		x = a >> 32;
		y = b >> 32;
	} else {
		x = (uint32_t)a;
		y = (uint32_t)b;
	}
	return ((uint64_t)y << 32) | x;
}

__attribute__((naked)) void os_dcmp_reversed(void)
{
	__asm__ volatile(
		"push {r4, r5, r6, lr}\n\tbl os_dcmp_reversed_key\n\tcmp r0, r1\n\tpop {r4, r5, r6, pc}\n"
	);
}

__attribute__((naked)) void os_dcmp_direct(void)
{
	__asm__ volatile(
		"push {r4, r5, r6, lr}\n\tbl os_dcmp_direct_key\n\tcmp r0, r1\n\tpop {r4, r5, r6, pc}\n"
	);
}

/* ---- the double multiply. It ends in a call of the open double normaliser (stack arguments) */

/* ------------------------------------------------------------------ 0xD480AA64 */
/* stock 0xD480AA64 (Thumb): double multiply A * B (lo, hi pairs): a zero operand (either) gives 0:0; the sign is the xor of the signs, the exponent
 * ea + eb - 0x3F3.  The two 53-bit significands (hidden bit set) are multiplied by partial products of 32 x 32 bits kept as 32-bit
 * accumulations (the middle terms by mla, only the low 32 bits of each), folded into a 64-bit significand r1:r0 with the 12 low bits in r2 / r3
 * as the guard pair, and the open normaliser os_dnorm packs, with the stack words 0, sign, exponent - 12. */
uint64_t os_dmul(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi)
{
	uint32_t sign = (ahi ^ bhi) & 0x80000000u, e, a1, b1, p0lo, r4, r5, r6, r7, r2, fp, ip, lr, r3, r0, r1, c;
	uint64_t q;

	ahi &= 0x7FFFFFFFu;
	bhi &= 0x7FFFFFFFu;
	if ((alo | ahi) == 0 || (blo | bhi) == 0)
		return 0;
	e = ((bhi >> 20) & 0x7FF) + ((ahi >> 20) & 0x7FF) - 0x3F3;
	q = (uint64_t)alo * blo;
	p0lo = (uint32_t)q;
	r4 = (uint32_t)(q >> 32);
	a1 = (ahi & 0xFFFFF) | 0x100000;
	b1 = (bhi & 0xFFFFF) | 0x100000;
	r4 = a1 * blo + r4;
	r7 = (blo >> 10) | (b1 << 22);
	r5 = a1 >> 10;
	fp = alo * b1 + r4;
	ip = b1 >> 10;
	r4 = (alo >> 10) | (a1 << 22);
	q = (uint64_t)r4 * r7;
	r6 = (uint32_t)q;
	r5 = r5 * r7 + (uint32_t)(q >> 32);
	lr = r6 << 20;
	r4 = r4 * ip + r5;
	r7 = r4 << 20;
	c = p0lo < lr;
	r5 = p0lo - lr;
	r7 |= r6 >> 12;
	ip = fp - r7 - c;
	r7 = (alo >> 26) | (a1 << 6);
	r2 = (blo >> 26) | (b1 << 6);
	q = (uint64_t)r7 * r2;
	r4 -= (uint32_t)q;
	r3 = (r5 >> 20) | (ip << 12);
	c = r3 + r6 < r3;
	r0 = r4 + (ip >> 20) + c;
	q = (uint64_t)r0 + (uint64_t)r7 * r2;
	r0 = (uint32_t)q;
	r1 = (uint32_t)(q >> 32);
	r2 = (r5 & 0xFFFFF) << 12;
	r3 += r6;
	return os_dnorm(r0, r1, r2, r3, 0, sign, e - 0xC);
}

/* ---- It calls the open 64-bit shifts and takes three stack arguments */

/* ------------------------------------------------------------------ 0xD480AEC4 */
/* stock 0xD480AEC4 (Thumb): normalises the 64-bit significand r1:r0 so its top bit is bit 63 (shift n = clz), folds the bits of the
 * guard pair r3:r2 (shifted the same way) into a sticky bit, then packs 53 bits: significand >> 11 into r1:r0, the exponent (s2 - n + 10,
 * a negative one gives 0:0) in the high word at bit 20, adds the 64-bit s1:s0 (sign / bias) and rounds with the 11 bits that fall off
 * (the 64-bit round).  A zero input with a zero guard pair gives 0. */
uint64_t os_dnorm(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3, uint32_t s0, uint32_t s1, uint32_t s2)
{
	uint32_t n = r1 ? (uint32_t)__builtin_clz(r1) : (r0 ? (uint32_t)__builtin_clz(r0) : 32) + 32, lo4, hi7, g, e, rl, rh;
	uint64_t v = os_lsl64(r0, r1, n);

	lo4 = (uint32_t)v;
	hi7 = (uint32_t)(v >> 32);
	if (((lo4 | r2) | (hi7 | r3)) == 0)
		return v;
	if ((r2 | r3) != 0) {
		uint64_t sh = os_lsr64(r2, r3, 0x40 - n), lost = os_lsl64(r2, r3, n);
		uint32_t sticky = ((uint32_t)lost | (uint32_t)(lost >> 32)) != 0;

		lo4 |= (uint32_t)sh | sticky;
		hi7 |= (uint32_t)(sh >> 32);
	}
	g = lo4 << 21;
	e = s2 - n + 10;
	lo4 = (lo4 >> 11) | (hi7 << 21);
	hi7 >>= 11;
	if ((int32_t)e < 0)
		return 0;
	rl = lo4;
	rh = (e << 20) + hi7;
	rh += s1 + (rl + s0 < rl);
	rl += s0;
	return fl_round64(rl, rh, 0, g);
}

/* ------------------------------------------------------------------ 0xD480AB92, 0xD480ABB4 */
/* stock 0xD480AB92 (Thumb): int32 x to double: |x| through the normaliser with the sign in bit 31 of the stack word s1 and the exponent base 0x433. */
uint64_t os_int_to_double(uint32_t x)
{
	uint32_t s = x >> 31;

	x = (x ^ (uint32_t)((int32_t)x >> 31)) + s;
	return os_dnorm(x, 0, 0, 0, 0, s << 31, 0x433);
}

/* stock 0xD480ABB4 (Thumb): uint32 x to double: the normaliser with sign 0 and the exponent base 0x433. */
uint64_t os_u2d(uint32_t x)
{
	return os_dnorm(x, 0, 0, 0, 0, 0, 0x433);
}

/* ---- the double rounding 0x87D0, the first user of the open flag comparisons */

uint64_t os_dcmp_reversed_key(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint64_t os_dcmp_direct_key(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);

/* stock 0x87D0 (x = hi:lo a double; r1-r3 and the flags scratch, r12 untouched, r4-r8 saved): the sign is dropped for a negative x (the compare with 0.0 not
 * `bhs`, the sign bit of the high word flipped) , f = os_d2i(x), g = os_d2i(x + 1.0) and the result is g when (f + g) / 2 (os_i2d, os_scalbn by -1) is not
 * below x in the order of os_dcmp (the C flag of the stock `bl 0x440F0` ; `bhs`), else f; negated when the sign was dropped.  The flags of the two
 * stock comparisons are read from the compare keys os_dcmp_key_*: `bhs` is x >= y, unsigned, on the two words returned in r0 / r1. */
uint32_t os_dround(uint32_t lo, uint32_t hi)
{
	uint32_t neg = 0, f, g, r;
	uint64_t k, t;

	k = os_dcmp_reversed_key(lo, hi, 0, 0);
	if ((uint32_t)k < (uint32_t)(k >> 32)) {
		hi ^= 0x80000000u;
		neg = 1;
	}
	f = os_double_to_int(lo, hi);
	t = os_dadd(lo, hi, 0, 0x3FF00000);
	g = os_double_to_int((uint32_t)t, (uint32_t)(t >> 32));
	t = os_int_to_double(f + g);
	t = os_scalbn_lib((uint32_t)t, (uint32_t)(t >> 32), 0xFFFFFFFFu);
	k = os_dcmp_direct_key((uint32_t)t, (uint32_t)(t >> 32), lo, hi);
	r = (uint32_t)k >= (uint32_t)(k >> 32) ? g : f;
	return neg ? -r : r;
}

/* ---- the double scaling by a power of two (ldexp-like) */

/* ------------------------------------------------------------------ 0xD480AB48 */
/* stock 0xD480AB48 (Thumb): double (lo, hi) times 2^n, n an int32: a zero magnitude is returned as it is; the biased exponent e of the
 * input plus n, taken as a 64-bit signed sum, not above 0 gives 0:0; else n << 20 is added to the high word (no overflow handling). */
uint64_t os_scalbn_lib(uint32_t lo, uint32_t hi, uint32_t n)
{
	uint64_t x = (uint64_t)hi << 32 | lo;
	int64_t e = (int64_t)(hi >> 20 & 0x7FF) + (int32_t)n;

	if (x << 1 != 0)
		x = e > 0 ? x + ((uint64_t)n << 52) : 0;
	return x;
}
