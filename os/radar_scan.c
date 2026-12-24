/* radar_scan.c - stock 88W8964 ARM function rewritten in C: the radar detector 0x205A0, which looks at the last pulses the hardware noted. */
#include "map.h"
#include "records.h"
#include "firmware.h"

uint32_t os_radar_match(uint32_t a, uint32_t b, uint32_t c, const uint8_t *d, uint8_t *e);
uint32_t os_radar_width_check(uint32_t a, uint32_t b, uint32_t c, uint32_t d);
uint32_t os_copy8(uint8_t *d, const uint8_t *s);


/* stock 0x205A0 (a; the stock pushes r0, r4-fp, lr: r1-r3 and r12 change).  G = RADAR_STATE is the state block (mode word +0x24 = 1 / 2 / 3, the byte +3 a
 * unit, +1 / +0x1C and +2 / +0x20 the read pointer of a ring of 10 entries of 64 bytes at [G + 0x54], its size +0x58, +0x10 / +0x14 / +8 / +0xC / +0x18 counters),
 * K = RADAR_LISTS a 0x1F0 + 0x50 byte work area.  Clears K (0x118 bytes, the words +0x118..+0x13C and +0x168..+0x19C, 0x50 bytes at +0x1F0), derives a threshold th and
 * a count bc from
 * the mode (mode 3 looks at a[0x138]), then reads the hardware pointers REG_RADAR_WRITE (bit 10 = wrap, low 10 bits = index; the word REG_RADAR_PULSES_MAX = ring
 * size) into G,
 * and for up to 10 ring entries e (copying the first 8 bytes to RADAR_NOW + 8 i; a used entry (bit 0) with rate e[2] (at least 2) updates the maximum and the minimum, when
 * e[7] is not 0xFF it asks 0x2032C for the unit lists (the counters at sp + 0x40, 7 of them), e[7] is stored in the word list RADAR_LEVELS_1; an entry with bits 1
 * and 2 set is
 * checked against a window per mode (a ROM division) and counted).  Without a counted entry the maximum and minimum are passed to 0x20DC4; its acceptance
 * leads to the candidate scan (list RADAR_LISTS + 40 k: the result is 1 when an accepted list has at least bc entries); with counted entries >= th the 10 entries
 * are looked at
 * for the pattern of their 0x38 bytes (direction changes), the unit weights vs the halfword limits.  A result of 1 bumps G[8] and publishes the 0x50 bytes of
 * RADAR_NOW to RADAR_FOUND
 * and the word list copies at K + 0x140 / 0x150 / 0x160.  Else G[0x14] is bumped.  Returns 1 or 0. */
uint32_t os_radar_scan(uint32_t a)
{
	uint8_t b[8] = {0, 0, 0, 0, 0, 0, 0, 0};
	uint32_t sb, fp = 0, mn = 0xFF, th = 0, bc = 0, cnt = 0, n6c = 0, f64 = 0, f68 = 0, f70 = 0, r5 = 0, sl, m, t, i, x, e, v, bit, t3;

	sb = R32(RADAR_PULSES);
	zfill(RADAR_LISTS, 0x118);
	for (i = 0x118; i <= 0x13C; i += 4)
		R32(RADAR_LISTS + i) = 0;
	for (i = 0x168; i <= 0x19C; i += 4)
		R32(RADAR_LISTS + i) = 0;
	zfill(RADAR_LISTS + 0x1F0, 0x50);
	m = R32(RADAR_REGION);
	if (m == 1) {
		th = 1;
		bc = 4;
	} else if (m == 2) {
		th = 3;
		bc = 4;
	} else if (m == 3) {
		t = R32(a + DEV_CHANNEL_SET);
		if (t - 0x34 <= 0xC) {
			th = 0xB;
			bc = 2;
		} else if (t - 0x64 <= 0x28) {
			th = 1;
			bc = 4;
		}
	}
	v = R32(REG_RADAR_WRITE);
	R8(RADAR_WRITE_LAP) = (v >> 10) & 1;
	R32(RADAR_WRITE) = v & 0x3FF;
	v = R32(REG_RADAR_READ);
	R8(RADAR_READ_LAP) = (v >> 10) & 1;
	R32(RADAR_READ) = v & 0x3FF;
	t = R32(REG_RADAR_PULSES_MAX);
	R32(RADAR_PULSES_MAX) = t;
	if (t == 0)
		R32(RADAR_PULSES_MAX) = 0x400;
	for (sl = 0; sl < 10; sl++) {
		x = R32(RADAR_WRITE);
		i = R32(RADAR_READ);
		if (x == i && R8(RADAR_WRITE_LAP) == R8(RADAR_READ_LAP)) {
			t3 = R8(RADAR_READ_LAP);
			v = R32(REG_RADAR_WRITE);
			bit = (v >> 10) & 1;
			v &= 0x3FF;
			R8(RADAR_WRITE_LAP) = bit;
			R32(RADAR_WRITE) = v;
			if (v == i && bit == t3) {
				R32(REG_RADAR_READ) = R32(RADAR_READ) | (R8(RADAR_READ_LAP) << 10);
				break;
			}
		}
		e = sb + (i << 6);
		os_copy8((uint8_t *)(uintptr_t)(RADAR_NOW + 8 * sl), (const uint8_t *)(uintptr_t)e);
		if (R8(e + RDP_FLAGS) & 1) {
			uint32_t r7;

			v = R8(e + RDP_WIDTH);
			if (v < 2) {
				R8(e + RDP_WIDTH) = 2;
				v = 2;
			}
			if (v >= fp)
				fp = v;
			if (v <= mn)
				mn = v;
			r7 = R8(e + RDP_INTERVAL);
			if (r7 != 0xFF) {
				if (v < 5 || R8(e + RDP_LEVEL) < 0x42) {
					uint32_t u = r7 * R8(RADAR_UNIT);

					m = R32(RADAR_REGION);
					if (m == 1) {
						os_radar_match(u, v, 6, (const uint8_t *)(uintptr_t)RADAR_FCC, b);
					} else if (m == 2) {
						os_radar_match(u, v, 7, (const uint8_t *)(uintptr_t)RADAR_ETSI, b);
					} else if (m == 3) {
						t = R32(a + DEV_CHANNEL_SET);
						if (t - 0x34 <= 0xC)
							os_radar_match(u, v, 2, (const uint8_t *)(uintptr_t)RADAR_JAPAN_LOW, b);
						else if (t - 0x64 <= 0x28)
							os_radar_match(u, v, 7, (const uint8_t *)(uintptr_t)RADAR_JAPAN_HIGH, b);
					}
				}
				t = R8(sb + (R32(RADAR_READ) << 6) + RDP_INTERVAL);
				if (t != 0) {
					R32(RADAR_LEVELS_1 + 4 * n6c) = t;
					n6c = (n6c + 1) & 0xFF;
				}
			}
			e = sb + (R32(RADAR_READ) << 6);
			t = R8(e + RDP_FLAGS);
			if ((t & 2) && (t & 4)) {
				uint32_t x74, x78 = 0xFFFF, x7c = 0, r0 = 0xFF, r1 = 2, r2 = 1, skip = 0;

				x74 = R8(e + RDP_WIDTH);
				if (x74 == 0)
					x74 = 1;
				m = R32(RADAR_REGION);
				if (m == 1) {
					x7c = 0x64;
					r2 = 4;
					x78 = 0x105;
					r1 = 5;
					r0 = 0x32;
				} else if (m == 2) {
					x7c = 0x1E;
					r0 = 0x14;
					x78 = 0x205;
				} else if (m == 3) {
					t = R32(a + DEV_CHANNEL_SET);
					if (t - 0x34 <= 0xC) {
						skip = 1;
					} else if (t - 0x64 <= 0x28) {
						x7c = 0x64;
						r2 = 4;
						r1 = 5;
						r0 = 0x32;
						x78 = 0x317;
					}
				}
				if (!skip) {
					t = ROM_UDIV(r0 * r2, r1);
					if (!((int32_t)(t - 4) > (int32_t)x74) && !(x74 > x7c + 4) && x78 != 0xFFFF && R8(e + RDP_LEVEL) < 0x42) {
						f70 = 1;
						cnt = (cnt + 1) & 0xFF;
					}
				}
			}
		}
		x = R32(RADAR_PULSES_MAX);
		i = R32(RADAR_READ);
		if (i != x - 1) {
			R32(RADAR_READ) = i + 1;
		} else {
			R32(RADAR_READ) = 0;
			R8(RADAR_READ_LAP) = 1 - R8(RADAR_READ_LAP);
		}
	}
	if (f70) {
		uint32_t h84, h80, h7c, fm, x58, lr;

		if (cnt < th)
			goto done;
		h84 = R16(RADAR_FCC + 10 * 4);
		h80 = R16(RADAR_JAPAN_HIGH + 10 * 6);
		h7c = R16(RADAR_ETSI + 10 * 4);
		fm = R32(RADAR_REGION);
		x58 = R8(RADAR_UNIT);
		for (sl = 0; sl < 10; sl++) {
			uint32_t ent = sb + (sl << 6), len, r1, r6, r8, r7, ip, r0;

			t = R32(ent + RDP_FLAGS);
			if (!(t & 2))
				continue;
			if (r5 < 0x38) {
				do {
					R8(RADAR_PATTERN + r5) = R8(ent + RDP_SAMPLES + r5);
					r5 = (r5 + 1) & 0xFF;
				} while (r5 < 0x38);
			}
			lr = (fm == 1) ? h84 : ((fm == 3) ? h80 : h7c);
			r1 = 0;
			r6 = 0;
			r8 = 0;
			len = R8(ent + RDP_SAMPLE_COUNT);
			r7 = R8(RADAR_PATTERN);
			ip = R8(RADAR_PATTERN + 1);
			r0 = 1;
			if (len >= 0x10)
				len = 0x10;
			if (len != 0) {
				do {
					if (r7 > ip) {
						r6 = 1;
						if (r8 != 0) {
							r8 = 0;
							r1++;
						}
					}
					if (r7 < ip) {
						r8 = 1;
						if (r6 != 0) {
							r6 = 0;
							r1++;
						}
					}
					r0++;
					ip = R8(RADAR_PATTERN + r0);
					r7 = R8(RADAR_PATTERN + r0 - 1);
				} while (r0 <= len);
			}
			if (len == 0 || r1 <= 2) {
				if ((int32_t)(R8(ent + RDP_INTERVAL) * x58) >= (int32_t)(lr - x58)) {
					f68 = 1;
					continue;
				}
			}
			if (fm == 2) {
				f68 = 1;
				continue;
			}
			R32(COUNT_RADAR_REFUSED) = R32(COUNT_RADAR_REFUSED) + 1;
		}
		if (f68 == 0)
			goto done;
		R32(COUNT_RADAR_LONG) = R32(COUNT_RADAR_LONG) + cnt;
		f64 = 1;
		goto publish;
	}
	t = os_radar_width_check(fp, mn, 0, a);
	if (t == 0xFFFF)
		goto done;
	m = R32(RADAR_REGION);
	for (i = 0; i < 7; i++) {
		uint32_t p, r0, x2, x3;

		if (b[i] < bc)
			continue;
		p = RADAR_LISTS + 40 * i;
		r0 = 1;
		while (r0 < 10) {
			x2 = R32(p + 4 * r0);
			x3 = R32(p + 4 * r0 - 4);
			if (x2 == 0)
				break;
			if ((x2 - x3) * (x2 - x3) > 1 && (2 * x2 - x3) * (2 * x2 - x3) > 1 && ((x2 >> 1) - x3) * ((x2 >> 1) - x3) > 1)
				break;
			r0++;
		}
		if (r0 >= bc || ((i == 5 || i == 6) && m == 2)) {
			R32(COUNT_RADAR_SHORT) = R32(COUNT_RADAR_SHORT) + 1;
			f64 = 1;
			goto publish;
		}
	}
done:
	R32(COUNT_RADAR_NONE) = R32(COUNT_RADAR_NONE) + 1;
	return f64;
publish:
	R32(COUNT_RADARS) = R32(COUNT_RADARS) + 1;
	os_memmove_lib((uint8_t *)(uintptr_t)RADAR_FOUND, (const uint8_t *)(uintptr_t)RADAR_NOW, 0x50);
	R32(RADAR_LEVELS_1_KEPT) = R32(RADAR_LEVELS_1);
	R32(RADAR_LEVELS_1_KEPT + 4) = R32(RADAR_LEVELS_1 + 4);
	R32(RADAR_LEVELS_1_KEPT + 8) = R32(RADAR_LEVELS_1 + 8);
	R32(RADAR_LEVELS_1_KEPT + 12) = R32(RADAR_LEVELS_1 + 12);
	R32(RADAR_LEVELS_1_KEPT + 16) = R32(RADAR_LEVELS_1 + 16);
	R32(RADAR_LEVELS_1_KEPT + 20) = R32(RADAR_LEVELS_1 + 20);
	R32(RADAR_LEVELS_1_KEPT + 24) = R32(RADAR_LEVELS_1 + 24);
	R32(RADAR_LEVELS_1_KEPT + 28) = R32(RADAR_LEVELS_1 + 28);
	R32(RADAR_LEVELS_1_KEPT + 32) = R32(RADAR_LEVELS_1 + 32);
	R32(RADAR_LEVELS_1_KEPT + 36) = R32(RADAR_LEVELS_1 + 36);
	return f64;
}
