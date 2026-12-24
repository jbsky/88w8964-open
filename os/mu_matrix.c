/* mu_matrix.c - matrices of the beamforming feedback */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- 0x1E650 (the beamforming steering matrix: the Gram matrix of the rows of the feedback, its 2 x 2 / 3 x 3 rotation (0x1E34C), the product with
 * the feedback, then the signed byte pairs of the normalised result written to the output) */

uint32_t os_rotmat(uint32_t v, uint32_t m);

static inline int32_t qadd(int32_t a, int32_t b)
{
	int32_t r;

	__asm__("qadd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

/* (a + 0x200) >> 10 saturated to 16 bits (the add wraps) */
static inline int32_t rnd10(int32_t a)
{
	int32_t r, x = (int32_t)((uint32_t)a + 0x200);

	__asm__("ssat %0, #16, %1, asr #10" : "=r"(r) : "r"(x));
	return r;
}

/* (a + 4) >> 3 saturated to 16 bits (the add wraps) */
static inline int32_t rnd3(int32_t a)
{
	int32_t r, x = (int32_t)((uint32_t)a + 4);

	__asm__("ssat %0, #16, %1, asr #3" : "=r"(r) : "r"(x));
	return r;
}

/* (a + 0x4000) >> 15 saturated to 8 bits (the add wraps) */
static inline int32_t rnd15b(int32_t a)
{
	int32_t r, x = (int32_t)((uint32_t)a + 0x4000);

	__asm__("ssat %0, #8, %1, asr #15" : "=r"(r) : "r"(x));
	return r;
}

static inline int32_t smulbb(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smulbb %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

static inline int32_t smultb(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smultb %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

static inline int32_t lo(uint32_t a) { return (int16_t)a; }
static inline int32_t hi(uint32_t a) { return (int16_t)(a >> 16); }

/* w[i] *= scale >> 8 on the two halfwords of the first n words */
static void scale_words(uint32_t *w, int32_t n, int32_t scale)
{
	int32_t i;

	for (i = 0; i < n; i++) {
		int32_t re = lo(w[i]) * scale, im = hi(w[i]) * scale;

		w[i] = pk((int16_t)(re >> 8), (int16_t)(im >> 8));
	}
}

/* 0x1E650: s = a parameter block (byte 0x15 = scale it by byte 0x16, else only when the rotation term is small), q = a descriptor
 * (halfword 8: bits 3..5 = cols, the columns of m, bits 6..8 = rows, the streams), m = rows x cols complex words (re low, im
 * high), out = the signed byte pairs, rows halfwords per column.  g = the Gram matrix of the rows of m, (row i . conj(row j) for
 * i < j, Q10 words, rows * (rows - 1) / 2 of them); a 2 x 2 (rows = 2) or 3 x 3 (rows = 3, by 0x1E34C) rotation r is built from it
 * (scaled by byte 0x16 / 256, or by 1/4 when the rotation term k is within +-15), and w = r * m (rows x cols).  Each row of w
 * is then divided by its norm: n = sqrt(sum |w|^2 >> 4), t = ROM divide of (the halfword cols - 1 of the 8 constant bytes at STEER_WINDOW)
 * << 8 by n, and out receives (re, im) * ((t + 4) >> 3) as two signed bytes.  Only rows 0, 2 and 3 are defined (the stock reads the
 * stack for rows 1 and 4..7).  Returns the address of the last output pair, or the descriptor halfword when rows = 0. */
uint32_t os_bf_steer(uint32_t s, uint32_t q, uint32_t m, uint32_t out)
{
	const int32_t K = 0x1000000;
	uint32_t g[21], rot[9], w[49], cw[2];
	uint32_t h, a, b, c, acc;
	int32_t rows, cols, i, j, k, n, re, im, kk = 0, t, root, bit, cnt, x, y;

	rot[0] = rot[1] = rot[2] = rot[3] = rot[4] = rot[5] = rot[6] = rot[7] = rot[8] = 0;
	g[0] = g[1] = g[2] = 0;
	h = R16(q + BFM_SHAPE);
	rows = (h >> 6) & 7;
	cols = (h >> 3) & 7;

	n = 0;
	for (i = 0; i < rows; i++) {
		for (j = i + 1; j < rows; j++) {
			re = 0;
			im = 0;
			for (k = 0; k < cols; k++) {
				a = R32(m + 4 * (i * cols + k));
				b = R32(m + 4 * (j * cols + k));
				re = qadd(re, smuad(a, b) >> 4);
				im = qadd(im, smusdx(a, b) >> 4);
			}
			g[n++] = pk(rnd10(re), rnd10(im));
		}
	}

	if (rows == 2) {
		kk = qsub(K, smuad(g[0], g[0]) >> 4);
	} else if (rows == 3) {
		x = smuad(g[0], g[0]) >> 4;
		y = smuad(g[1], g[1]) >> 4;
		x += y;
		y = smuad(g[0], g[1]);
		t = smusdx(g[0], g[1]);
		a = ((uint32_t)(y >> 14) & 0xFFFF) | (((uint32_t)t << 2) & 0xFFFF0000);
		y = smuad(a, g[2]) >> 3;
		x += smuad(g[2], g[2]) >> 4;
		kk = qadd(qsub(K, x), y);
	}

	if (R8(s + BFS_CLEARED)) {
		scale_words(g, rows <= 2 ? 1 : 3, R8(s + BFS_CLEARED + 1));
	} else if ((uint32_t)(kk + 0xF) < 0x1F) {
		scale_words(g, rows <= 2 ? 1 : 3, 0x40);
	}

	if (rows == 2) {
		rot[0] = 0x2000;
		rot[3] = 0x2000;
		x = -(lo(g[0]) >> 1);
		y = hi(g[0]) >> 1;
		rot[2] = pk(x, y);
		rot[1] = pk(x, -y);
	} else if (rows == 3) {
		os_rotmat((uint32_t)(uintptr_t)g, (uint32_t)(uintptr_t)rot);
	}

	for (i = 0; i < rows; i++) {
		for (j = 0; j < cols; j++) {
			re = 0;
			im = 0;
			for (k = 0; k < rows; k++) {
				a = rot[i * rows + k];
				b = R32(m + 4 * (k * cols + j));
				re = qadd(re, smuad(b, a) >> 4);
				im = qadd(im, smusdx(a, b) >> 4);
			}
			w[i * cols + j] = pk(rnd10(re), rnd10(im));
		}
	}

	cw[0] = R32(STEER_WINDOW);
	cw[1] = R32(STEER_WINDOW + 4);
	if (rows <= 0)
		return h;

	for (i = 0; i < rows; i++) {
		acc = 0;
		for (j = 0; j < cols; j++)
			acc = qadd(acc, smuad(w[i * cols + j], w[i * cols + j]) >> 4);
		if ((int32_t)acc <= 0)
			acc = -acc;
		cnt = 32 - (acc ? __builtin_clz(acc) : 32);
		cnt >>= 1;
		bit = (2 * cnt < 32) ? (int32_t)(1u << (2 * cnt)) : 0;
		root = 0;
		for (k = cnt + 1; k > 0; k--) {
			uint32_t sum = (uint32_t)root + (uint32_t)bit;

			root = (uint32_t)root >> 1;
			if (acc > sum) {
				acc -= sum;
				root += bit;
			}
			bit = (uint32_t)bit >> 2;
		}
		c = cols ? (cw[(cols - 1) >> 1] >> (16 * ((cols - 1) & 1))) & 0xFFFF : 0;
		t = STOCK(ROM_DIVIDE_SIGNED, int32_t (*)(int32_t, int32_t))((int32_t)(c << 8), root);
		t = rnd3(t);
		for (j = 0; j < cols; j++) {
			a = w[i * cols + j];
			re = rnd15b(smulbb(a, t));
			im = rnd15b(smultb(a, t));
			R8(out + 2 * i + 2 * rows * j) = re;
			R8(out + 2 * i + 2 * rows * j + 1) = im;
		}
	}
	return out + 2 * (rows - 1);
}

uint32_t os_rate_fields(uint32_t p, uint32_t d, int32_t n, uint32_t o);
uint32_t os_steer_rot(uint32_t q, uint32_t a, uint32_t v);

/* 0x1F000 (p = the group, BFS; d = BFM): the matrices of the group are made of the reports of its stations.
 * Each report starts with its 3 byte rate word (streams - 1 in bits 0..2, columns - 1 in bits 3..5, width, guard and the angle widths above), then the packed angles; the
 * rate words go to os_rate_fields (non zero: returns 1). Then for each of the symbols counted by that: every 4th one unpacks 4 rounds of angles of each station in
 * BFS_ANGLES (cnt = streams * (2 * columns - streams - 1) halfwords per station and round, two field widths, read from a 32 bit window refilled 16 bits at a time), every
 * one rotates them into a steering matrix per station (os_steer_rot) and passes the stacked matrices to os_bf_steer, which appends rows * columns byte pairs to
 * BFM_MATRICES. Returns 0.
 * Defined for 2 or 3 stations (the stock reads the stack for the rate words of the others) with the columns >= the streams of each. */
uint32_t os_bf_feedback(uint32_t p, uint32_t d)
{
	uint32_t R[4], Wp[4], v[24];
	uint32_t rw, ptr, p5, ip, dst, r8, ang, out, maskA, maskB, h;
	int32_t cnt[4], shf[4], n, total, nsym, u, a, c, e, sb, sl, rep, t, wA, wB, sh, vo, k, cu;

	Wp[0] = R32(p + BFS_REPORTS);
	n = R8(p + BFS_COUNT);
	Wp[1] = R32(p + BFS_REPORTS + 4);
	Wp[2] = R32(p + BFS_REPORTS + 8);
	Wp[3] = 0;
	out = d + BFM_MATRICES;
	R[0] = R[1] = R[2] = R[3] = 0;
	total = 0;
	for (k = 0; k < n; k++) {
		ptr = Wp[k];
		rw = R8(ptr);
		rw |= R8(ptr + 1) << 8;
		rw |= R8(ptr + 2) << 16;
		R[k] = rw;
		a = (rw & 7) + 1;
		c = ((rw >> 3) & 7) + 1;
		e = (a ^ 3) & 1;
		cnt[k] = a * (2 * c - a - 1);
		shf[k] = e << 3;
		Wp[k] = ptr + 3 + a - e;
		total += cnt[k];
	}
	nsym = 0;
	if (os_rate_fields((uint32_t)(uintptr_t)R, d, n, (uint32_t)(uintptr_t)&nsym))
		return 1;
	ang = 0;
	for (k = 0; k < nsym; k++) {
		if ((k & 3) == 0) {
			dst = R32(p + BFS_ANGLES);
			for (u = 0; u < n; u++) {
				r8 = dst;
				cu = cnt[u];
				rw = R[u];
				ptr = Wp[u];
				sh = shf[u];
				c = ((rw >> 3) & 7) + 1;
				a = (rw & 7) + 1;
				if (rw & 0x800) {
					wB = (rw & 0x400) ? 7 : 5;
					wA = (rw & 0x400) ? 9 : 7;
				} else {
					wB = (rw & 0x400) ? 4 : 2;
					wA = (rw & 0x400) ? 6 : 4;
				}
				maskA = (1u << wA) - 1;
				maskB = (1u << wB) - 1;
				ip = R32(ptr);
				p5 = ptr + 4;
				ip >>= sh;
				for (rep = 0; rep < 4; rep++) {
					for (sl = 0; sl < a; sl++) {
						sb = c - sl - 1;
						if (sb <= 0)
							continue;
						for (t = 0; t < sb; t++) {
							R16(r8) = ip & maskA;
							r8 += 2;
							sh += wA;
							ip >>= wA;
							if (sh > 16) {
								ip |= (uint32_t)R16(p5) << (32 - sh);
								p5 += 2;
								sh -= 16;
							}
						}
						for (t = 0; t < sb; t++) {
							R16(r8) = ip & maskB;
							r8 += 2;
							sh += wB;
							ip >>= wB;
							if (sh > 16) {
								ip |= (uint32_t)R16(p5) << (32 - sh);
								p5 += 2;
								sh -= 16;
							}
						}
					}
					r8 += 2 * (total - cu);
				}
				shf[u] = sh;
				Wp[u] = p5 - 4;
				dst += 2 * cu;
			}
			ang = R32(p + BFS_ANGLES);
		}
		vo = 0;
		for (u = 0; u < n; u++) {
			os_steer_rot((uint32_t)(uintptr_t)&R[u], ang, (uint32_t)(uintptr_t)&v[vo]);
			a = (R[u] & 7) + 1;
			c = (R8(d + BFM_SHAPE) >> 3) & 7;
			ang += cnt[u] * 2;
			vo += a * c;
		}
		os_bf_steer(p, d, (uint32_t)(uintptr_t)v, out);
		h = R16(d + BFM_SHAPE);
		out += 2 * ((h >> 3) & 7) * ((h >> 6) & 7);
	}
	return 0;
}

/* ---- 0x1E34C (the 3 x 3 matrix of 16-bit complex pairs built from a vector of three complex words, Q-format DSP arithmetic), 0x1DD2C (the rate
 * fields of a descriptor from a list of rate words: streams, width, coding, and the bits per symbol) */

static inline int32_t smuadx(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smuadx %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

static inline int32_t smusd(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smusd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

/* round (+ 0x100, no saturation) then ssat 16 of the value >> 9 */
static inline int32_t rnd16(int32_t a)
{
	int32_t r, x = (int32_t)((uint32_t)a + 0x100);

	__asm__("ssat %0, #16, %1, asr #9" : "=r"(r) : "r"(x));
	return r;
}

/* 0x1E34C: v = three complex words (re low, im high), m = nine words.  The diagonal is 1 - |v_i|^2 (Q24 then >> 9, saturated), the
 * off-diagonal pairs are conj(v_j) * v_k - 1024 * v_l (and the conjugate in the mirror slot).  Returns the last word stored. */
uint32_t os_rotmat(uint32_t v, uint32_t m)
{
	const int32_t K = 0x1000000;
	uint32_t a, b, c;
	int32_t d, e, x, y;

	a = R32(v + 8);
	b = R32(v + 4);
	R32(m) = rnd16(K - (smuad(a, a) >> 4));
	R32(m + 0x10) = rnd16(K - (smuad(b, b) >> 4));
	c = R32(v);
	R32(m + 0x20) = rnd16(K - (smuad(c, c) >> 4));

	b = R32(v + 4);
	c = R32(v + 8);
	d = smusdx(c, b) >> 4;
	e = smuad(b, c) >> 4;
	a = R32(v);
	x = rnd16(e - lo(a) * 0x400);
	y = rnd16(d - hi(a) * 0x400);
	R32(m + 0xC) = pk(x, -y);
	R32(m + 4) = pk(x, y);

	c = R32(v + 8);
	a = R32(v);
	d = smuadx(a, c) >> 4;
	e = smusd(c, a) >> 4;
	b = R32(v + 4);
	x = rnd16(e - lo(b) * 0x400);
	y = rnd16(d - hi(b) * 0x400);
	R32(m + 0x18) = pk(x, -y);
	R32(m + 8) = pk(x, y);

	b = R32(v + 4);
	a = R32(v);
	c = R32(v + 8);
	d = smusdx(a, b) >> 4;
	e = smuad(b, a) >> 4;
	x = rnd16(e - lo(c) * 0x400);
	y = rnd16(d - hi(c) * 0x400);
	R32(m + 0x14) = pk(x, y);
	R32(m + 0x1C) = pk(x, -y);
	return pk(x, -y);
}

static inline uint32_t fld(uint32_t x, int lsb, int w)
{
	return (x >> lsb) & ((1u << w) - 1);
}

/* 0x1DD2C: p = n rate words (bits 0..2 the streams - 1 of a user, 3..5 the coding, 6..7 the width, 8..9 the guard, 11 the
 * format bit), d = the descriptor (words 8 and 0xC), o = the bits per symbol.  The rate words must agree on coding, width and guard,
 * at most four streams in all, and the coding at most 4: otherwise returns 1.  Fills the descriptor fields, *o = the data bits per
 * symbol of one stream at that width / guard, the symbol count field from it; returns 0. */
uint32_t os_rate_fields(uint32_t p, uint32_t d, int32_t n, uint32_t o)
{
	uint32_t w8, wc, g, s0, s1, s2, bits;
	uint32_t bad, w;
	int32_t i, t;

	w8 = R32(d + BFM_SHAPE) | 7;
	R32(d + BFM_SHAPE) = w8;
	w8 = bfi(w8, fld(R8(p), 3, 3) + 1, 3, 3);
	R32(d + BFM_SHAPE) = w8;
	g = fld(R16(p), 8, 2);
	wc = bfi(R32(d + BFM_GROUP), g >> 1, 24, 1);
	w8 = bfi(w8, g, 9, 1);
	R32(d + BFM_GROUP) = wc;
	w8 &= ~0xC00u;
	R32(d + BFM_SHAPE) = w8;
	w8 = bfi(w8, fld(R8(p), 6, 2), 12, 4);
	w8 &= ~0x1C0000u;
	w8 = (w8 + 0x80000) & 0x1FFFFF;
	bad = fld(w8, 3, 3) > 4;
	wc &= ~0x7E000080u;
	R32(d + BFM_SHAPE) = w8;
	R32(d + BFM_GROUP) = wc;
	wc = bfi(wc, fld(R16(p), 11, 1), 31, 1);
	R32(d + BFM_GROUP) = wc;
	for (i = 0; i < n - 1; i++) {
		uint32_t a = R32(p + 4 * i), b = R32(p + 4 * i + 4);

		bad |= fld(b, 3, 3) != fld(a, 3, 3);
		bad |= fld(b, 6, 2) != fld(a, 6, 2);
		bad |= fld(b, 8, 2) != fld(a, 8, 2);
	}
	if (bad)
		return 1;
	s0 = (R8(p) & 7) + 1;
	wc = bfi(wc, s0, 0, 3);
	s1 = (R8(p + 4) & 7) + 1;
	wc = bfi(wc, s1, 18, 3);
	R32(d + BFM_GROUP) = wc;
	if (n > 2) {
		s2 = (R8(p + 8) & 7) + 1;
		R32(d + BFM_GROUP) = bfi(wc, s2, 21, 3);
	} else {
		R32(d + BFM_GROUP) = wc & ~0xE00000u;
		s2 = 0;
	}
	s2 += s0 + s1;
	if ((int32_t)s2 > 3)
		return 1;
	w8 = bfi(w8, s2, 6, 3);
	w = fld(w8, 12, 4);
	R32(d + BFM_SHAPE) = w8;
	if (w == 0)
		bits = g == 0 ? 0x34 : g == 1 ? 0x1E : 0x10;
	else if (w == 1)
		bits = g == 0 ? 0x6C : g == 1 ? 0x3A : 0x1E;
	else if (w == 2)
		bits = g == 0 ? 0xEA : g == 1 ? 0x7A : 0x3E;
	else if (g == 0)
		return 1;
	else
		bits = g == 1 ? 0xF4 : 0x7C;
	t = (int32_t)(fld(w8, 3, 3) * bits * fld(w8, 6, 3) * 2) / 4;
	wc = R32(d + BFM_GROUP);
	wc = bfi(wc, (uint32_t)t, 8, 10);
	wc = bfi(wc, fld((uint32_t)t, 10, 4), 3, 4);
	R32(d + BFM_GROUP) = wc;
	R32(o) = bits;
	return 0;
}

#define TRIG 0x46AC8            /* the stock table of the (cos, sin) Q15 pairs */

/* the pair (low of a, low of b << 16) */
static inline uint32_t pk16(uint32_t a, uint32_t b)
{
	return (a & 0xFFFF) | (b << 16);
}

/* stock `pkhbt d, a, b, lsl #1`: low half of a, bits 15..30 of b */
static inline uint32_t pk1(int32_t a, int32_t b)
{
	return ((uint32_t)a & 0xFFFF) | (((uint32_t)b << 1) & 0xFFFF0000);
}

static inline uint32_t trig(int32_t ang, uint32_t mul, uint32_t add)
{
	int32_t i = (int16_t)((uint32_t)ang * mul + add);

	return R32(TRIG + 4 * (uint32_t)i);
}

/* 0x1EC90: q = the rate word (bits 0..2 the rows - 1, 3..5 the columns - 1, bits 10 and 11 the angle widths), a = the angle list
 * (signed halfwords, read from its end backward), v = the matrix (rows x columns words, a Q14 complex pair each).  Sets v to the
 * identity, then for each row r from the last up: the Givens rotations of the columns j > r against the column r (the first angle
 * width), and the phase rotations of the columns r..C-2 (the second width).  Returns the last row counter, -1. */
uint32_t os_steer_rot(uint32_t q, uint32_t a, uint32_t v)
{
	uint32_t b, w, rows, cols, rn, cn, p, ip, t, s1, s2, x;
	int32_t i, j, r, row, k1, k2, off, idx;

	b = R8(q);
	rows = (b & 7) + 1;
	cols = ((b >> 3) & 7) + 1;
	idx = 0;
	for (i = 0; i < (int32_t)rows; i++) {
		for (j = 0; j < (int32_t)cols; j++)
			R32(v + 4 * (idx + j)) = 0;
		R16(v + 4 * (cols + 1) * i) = 0x4000;
		idx += cols;
	}
	w = R32(q);
	if (w & 0x800) {
		k1 = w & 0x400 ? 7 : 5;
		k2 = w & 0x400 ? 9 : 7;
	} else {
		k1 = w & 0x400 ? 4 : 2;
		k2 = w & 0x400 ? 6 : 4;
	}
	off = 0;
	for (i = 0; i < (int32_t)rows; i++)
		off += 2 * cols - 2 - 2 * i;
	p = a + 2 * off - 2;
	for (r = rows - 1; r >= 0; r--) {
		uint32_t fp = p;
		int32_t c1;

		b = R8(q);
		c1 = (b >> 3) & 7;
		cn = c1 + 1;
		rn = (b & 7) + 1;
		if (c1 > r) {
			uint32_t pa = v + 4 * (r * cn + r), pb = pa + 4 * cn;

			s1 = 0x400 >> (k1 + 2);
			s2 = 0x400 >> (k1 + 3);
			for (j = c1; j > r; j--) {
				uint32_t pj = v + 4 * (r * cn + j), p1, p2;
				int32_t ang = (int16_t)R16(fp);
				uint32_t ra;

				fp -= 2;
				ra = R16(pa);
				x = pk16(ra, R16(pj));
				t = trig(ang, s1, s2);
				R16(pa) = smusd(x, t) >> 15;
				R16(pj) = smuadx(x, t) >> 15;
				p1 = pb;
				p2 = pj + 4 * cn;
				for (row = r + 1; row < (int32_t)rn; row++) {
					uint32_t u = R32(p1), z = R32(p2);
					uint32_t im = (u >> 16) | (z & 0xFFFF0000), re = (u & 0xFFFF) | (z << 16);

					R32(p1) = pk1(smusd(re, t) >> 15, smusd(im, t));
					R32(p2) = pk1(smuadx(re, t) >> 15, smuadx(im, t));
					p1 += 4 * cn;
					p2 += 4 * cn;
				}
			}
		}
		ip = p - 2 * (cols - r) + 2;
		p = ip;
		b = R8(q);
		cn = ((b >> 3) & 7) + 1;
		rn = (b & 7) + 1;
		s1 = 0x400 >> k2;
		s2 = 0x400 >> (k2 + 1);
		for (j = (int32_t)cn - 2; j >= r; j--) {
			int32_t ang = (int16_t)R16(ip);
			uint32_t pp = v + 4 * (r * cn + j);

			ip -= 2;
			t = trig(ang, s1, s2);
			for (row = r; row < (int32_t)rn; row++) {
				x = R32(pp);
				R32(pp) = pk1(smusd(x, t) >> 15, smuadx(x, t));
				pp += 4 * cn;
			}
		}
		p = p - 2 * (cols - r) + 2;
	}
	return (uint32_t)r;
}
