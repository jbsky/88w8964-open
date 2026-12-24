/* lib.c - memory, strings, 64-bit shifts and divisions */
#include "map.h"
#include "firmware.h"

/* ---- the 64-bit divisions of the D48 library (Thumb: 0xD480A5BC signed, 0xD480AD14 unsigned) and 0x359F0 */

/* n / d one bit at a time, the remainder in *rem; d = 0 gives all ones and n, as the stock loop */
__attribute__((used, noinline)) uint64_t os_udiv64_body(uint64_t n, uint64_t d, uint64_t *rem)
{
	uint64_t q = 0;
	int32_t i;

	for (i = 63; i >= 0; i--)
		if (n >> i >= d) {
			n -= d << i;
			q |= 1ull << i;
		}
	*rem = n;
	return q;
}

/* the quotient rounds to 0 and the remainder has the sign of n */
__attribute__((used, noinline)) uint64_t os_sdiv64_body(int64_t n, int64_t d, uint64_t *rem)
{
	uint64_t q, r;

	q = os_udiv64_body(n < 0 ? 0 - (uint64_t)n : (uint64_t)n, d < 0 ? 0 - (uint64_t)d : (uint64_t)d, &r);
	*rem = n < 0 ? 0 - r : r;
	return (n < 0) != (d < 0) ? 0 - q : q;
}

/* the results of both: quotient r1:r0, remainder r3:r2 (run-time library convention), r12 kept (the stock unsigned one saves it) */
#define DIV64(name, body) \
__attribute__((naked)) void name(void) \
{ \
	__asm__ volatile("push {r12, lr}\n\tsub sp, sp, #16\n\tadd r12, sp, #8\n\tstr r12, [sp]\n\tbl " #body \
			 "\n\tldr r2, [sp, #8]\n\tldr r3, [sp, #12]\n\tadd sp, sp, #16\n\tpop {r12, pc}"); \
}

/* stock 0xD480AD14 */
DIV64(os_udiv64, os_udiv64_body)
/* stock 0xD480A5BC */
DIV64(os_sdiv64, os_sdiv64_body)

/* stock 0x359F0 (p), deferred part of the host command 0x1178: the byte p + 8, which the stock gives to an empty function (0xD480831C, `bx lr`) */
uint32_t os_cmd_1178(uint32_t p)
{
	return R8(p + 8);
}

/* ---- the rand LCG, memset, memcmp */

/* OS_CFLAGS: -fno-ivopts */

/* ------------------------------------------------------------------ 0xD480A654 */
/* stock 0xD480A654 (Thumb): the linear congruential generator, seed = *RAND_SEED * 0x41C64E6D + 0x3039 stored back; the result is seed >> 1. */
uint32_t os_rand(void)
{
	uint32_t s = R32(RAND_SEED) * 0x41C64E6Du + 0x3039;

	R32(RAND_SEED) = s;
	return s >> 1;
}

/* ------------------------------------------------------------------ 0xD480A6B8 */
/* stock 0xD480A6B8 (Thumb, memset(d, n, v): note the order, the count is the second argument): n bytes of the low byte of v; the result is
 * d + n (the post-incremented pointer).  Stock leaves r1 = 0xFFFFFFFF and r2 = the byte. */
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v)
{
	uint32_t p = (uint32_t)(uintptr_t)d;

	v &= 0xFF;
	while (n--) {
		R8(p++) = v;
	}
	return p;
}

/* ------------------------------------------------------------------ 0xD480A6DC */
/* stock 0xD480A6DC (Thumb, memcmp(a, b, n)): the difference a[i] - b[i] of the first differing bytes (as a 32-bit value), 0 when the n bytes
 * are equal or n = 0. */
int32_t os_memcmp_lib(const uint8_t *a, const uint8_t *b, uint32_t n)
{
	uint32_t i;
	int32_t d = 0;

	for (i = 0; i < n; i++) {
		d = (int32_t)a[i] - (int32_t)b[i];
		if (d)
			break;
	}
	return d;
}

/* ---- 64-bit shifts, the rand LCG, memmove, strcpy */

/* ARM register-specified shifts: the amount is the low byte of the register, 32 or more gives 0 (asr: the sign) */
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

static inline __attribute__((always_inline)) uint32_t asrr(uint32_t x, uint32_t s)
{
	s &= 0xFF;
	return (uint32_t)((int32_t)x >> (s >= 32 ? 31 : s));
}

/* ------------------------------------------------------------------ 0xD480A616 */
/* stock 0xD480A616 (Thumb, 2-aligned): the 64-bit value hi:lo << n, n signed as the stock `cmp r2,#0x20 ; blt`: n >= 32 (signed) gives
 * (lo << (n - 32)) in the high word and 0 below; else hi = (hi << n) | (lo >> (32 - n)), lo <<= n, each shift by a register. */
uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n)
{
	uint32_t h, l;

	if ((int32_t)n >= 32) {
		h = lslr(lo, n - 32);
		l = 0;
	} else {
		h = lslr(hi, n) | lsrr(lo, 32 - n);
		l = lslr(lo, n);
	}
	return ((uint64_t)h << 32) | l;
}

/* ------------------------------------------------------------------ 0xD480A634 */
/* stock 0xD480A634 (Thumb): hi:lo >> n logical, n signed compared with 32 as above: n >= 32: lo = hi >> (n - 32), hi = 0; else
 * lo = (lo >> n) | (hi << (32 - n)), hi >>= n. */
uint64_t os_lsr64(uint32_t lo, uint32_t hi, uint32_t n)
{
	uint32_t h, l;

	if ((int32_t)n >= 32) {
		l = lsrr(hi, n - 32);
		h = 0;
	} else {
		l = lsrr(lo, n) | lslr(hi, 32 - n);
		h = lsrr(hi, n);
	}
	return ((uint64_t)h << 32) | l;
}

/* ------------------------------------------------------------------ 0xD480AD76 */
/* stock 0xD480AD76 (Thumb, 2-aligned): hi:lo >> n arithmetic.  n >= 32 (signed): lo = hi asr (n - 32), hi = (hi asr 31) | (lo asr 31);
 * else lo = (lo >> n) | (hi << (32 - n)), hi = hi asr n. */
uint64_t os_asr64(uint32_t lo, uint32_t hi, uint32_t n)
{
	uint32_t h, l;

	if ((int32_t)n >= 32) {
		l = asrr(hi, n - 32);
		h = asrr(hi, 31) | asrr(l, 31);
	} else {
		l = lsrr(lo, n) | lslr(hi, 32 - n);
		h = asrr(hi, n);
	}
	return ((uint64_t)h << 32) | l;
}

/* ------------------------------------------------------------------ 0xD480A678 */
/* stock 0xD480A678 (Thumb, memmove(d, s, n)): when (d - s) < n unsigned (d inside the source run, including d == s) the bytes are copied
 * downwards, one at a time, and the result is s; else upwards: by words (ldm / stm) while d and s are both 4-aligned and 4 or more bytes
 * remain, then by bytes, and the result is d + n.  Stock touches r0-r3 (r4 saved), never r12. */
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n)
{
	uint32_t dd = (uint32_t)(uintptr_t)d, ss = (uint32_t)(uintptr_t)s;

	if (dd - ss < n) {
		uint32_t de = dd + n, se = ss + n;

		while (n--) {
			se--;
			de--;
			R8(de) = R8(se);
		}
		return ss;
	}
	if (((dd | ss) & 3) == 0) {
		while (n >= 4) {
			uint32_t w = R32(ss);

			n -= 4;
			R32(dd) = w;
			dd += 4;
			ss += 4;
		}
	}
	while (n--) {
		uint32_t b = R8(ss++);

		R8(dd++) = b;
	}
	return dd;
}

/* ------------------------------------------------------------------ 0xD480A6F6 */
/* stock 0xD480A6F6 (Thumb, 2-aligned, strcpy(d, s)): copies the bytes of s up to and including the 0, returns d. */
uint32_t os_strcpy(uint8_t *d, const uint8_t *s)
{
	uint32_t dd = (uint32_t)(uintptr_t)d, ss = (uint32_t)(uintptr_t)s;
	uint32_t c, p = dd;

	do {
		c = R8(ss++);
		R8(p++) = c;
	} while (c != 0);
	return dd;
}

/* ---- the two pointer constants, the digit value, strtoul and strtol */

/* ------------------------------------------------------------------ 0xD480AD9C, 0xD480B4FC */
/* stock 0xD480AD9C (Thumb): the address of the ctype pointer cell 0xD480BA08 (a word holding the table pointer). */
uint32_t os_ctype_cell(void)
{
	return 0xD480BA08;
}

/* stock 0xD480B4FC (Thumb): the address of the errno cell ERRNO_CELL. */
uint32_t os_errno_cell(void)
{
	return ERRNO_CELL;
}

/* ------------------------------------------------------------------ 0xD480AF8C */
/* stock 0xD480AF8C (Thumb): value of the digit character c in the base b: c < 0x3A gives c - 0x30; then letters: t = c & ~0x20, t >= 0x41 gives
 * t - 0x37; the value is the result when it is below b (unsigned), else -1. */
uint32_t os_digit(uint32_t c, uint32_t base)
{
	uint32_t t;

	if (c < 0x3A)
		c -= 0x30;
	t = c & ~0x20u;
	if (t >= 0x41)
		c = t - 0x37;
	return c < base ? c : 0xFFFFFFFFu;
}

/* ------------------------------------------------------------------ 0xD480ADA4 */
/* stock 0xD480ADA4 (Thumb, strtoul core: s, end, base): reads the digits of s in the base (0 = 8 / 10 / 16 by the prefix "0" / "0x"), the
 * value kept as two 16-bit halves (lo = (base * lo + digit) & 0xFFFF, hi = base * hi + carry); *end (when end != 0) is set after the last
 * digit read (s itself when no digit was read, the 'x' of a prefix "0x" in a base other than 16); a hi half of 0x10000 or more sets errno
 * (the cell ERRNO_CELL) to 2 and the result is -1, else the value. */
uint32_t os_strtoul(const uint8_t *s, uint32_t *end, uint32_t base)
{
	uint32_t str = (uint32_t)(uintptr_t)s, p = str + 1, c = R8(str), seen = 0, ovf = 0, lo = 0, hi = 0;

	if (c == 0x30) {
		c = R8(p++);
		seen = 1;
		if (c == 0x78 || c == 0x58) {
			if (base == 0 || base == 0x10) {
				c = R8(p++);
				seen = 0;
				base = 0x10;
			}
		} else if (base == 0) {
			base = 8;
		}
	} else if (base == 0) {
		base = 10;
	}
	for (;;) {
		uint32_t d = os_digit(c, base), x;

		if ((int32_t)d < 0)
			break;
		x = base * lo + d;
		hi = base * hi + (x >> 16);
		lo = x & 0xFFFF;
		seen = 1;
		if (hi >= 0x10000)
			ovf = seen;
		c = R8(p++);
	}
	if (end)
		R32((uint32_t)(uintptr_t)end) = seen ? p - 1 : str;
	if (ovf) {
		R32(os_errno_cell()) = 2;
		return 0xFFFFFFFFu;
	}
	return lo | (hi << 16);
}

/* ------------------------------------------------------------------ 0xD480A708 */
/* stock 0xD480A708 (Thumb, strtol core: s, end, base): skips the characters whose ctype byte (table pointed to by *0xD480BA08, indexed by
 * the character) has bit 0 set, takes a sign, saves errno, clears it, calls strtoul on the rest; when end is set and holds the sign-skipped
 * start, it is replaced by s; when errno was set to 2 (overflow) the result of strtoul is returned and errno stays 2, else errno is restored
 * and the result is negated when the sign was '-'. */
uint32_t os_strtol(const uint8_t *s, uint32_t *end, uint32_t base)
{
	uint32_t str = (uint32_t)(uintptr_t)s, p = str, c, neg = 0, r, e = (uint32_t)(uintptr_t)end;
	uint32_t errp = os_errno_cell(), saved = R32(errp);

	for (;;) {
		c = R8(p++);
		if (c == 0)
			break;
		if (!(R8(R32(os_ctype_cell()) + c) & 1))
			break;
	}
	if (c != 0x2B) {
		if (c == 0x2D)
			neg = 1;
		else
			p--;
	}
	R32(errp) = 0;
	r = os_strtoul((const uint8_t *)(uintptr_t)p, end, base);
	if (e && R32(e) == p)
		R32(e) = str;
	if (R32(errp) == 2)
		return r;
	R32(errp) = saved;
	return neg ? -r : r;
}
