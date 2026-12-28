/* sta_plan.c - stock 88W8964 ARM function rewritten in C: the unit queue planner 0x40B44. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x55FB4, 20 B: SIGNAL_RATES: a signal (-dBm; the first line: the slowest rate), then the rate made for it: the number of a legacy one for a station without OFDM, with OFDM, the MCS for a HT one
 * (0xFF: its best one at 20 MHz) */
const uint8_t unit_cand_55fb4[20] NAMED(0x55FB4) = {
	0x05, 0x00, 0x05, 0xFF, 0x28, 0x03, 0x0C, 0x0F, 0x32, 0x02, 0x0B, 0x0D, 0x3C, 0x01, 0x0A, 0x0B,
	0x46, 0x00, 0x09, 0xFF
};
/* 0x44942, 18 B: halfword defaults, word 3 goes to h28[3] */
const uint16_t h28_defaults_44942[9] NAMED(0x44942) = {
	0x0000, 0x03FF, 0x03FF, 0x03FF, 0x0000, 0xFFFF, 0xFFFF, 0xFFFF, 0x0000
};

/* maps of RATE_MAPS: a bit for each MCS */
#define MAP_HT(c, k)	(RATE_MAPS + 16 * (c) + 8 * (k) - 16)	/* two words, 20 and 40 MHz: the HT MCS for c chains; k = RATE_COLUMN */
#define MAP_VHT(n)	(RATE_MAPS + 0x30 + 24 * (n))	/* [RATE_COLUMN][width]: the VHT MCS with n + 1 streams at 20, 40 and 80 MHz */
#define MAP_VHT_160(n)	(RATE_MAPS + 0x130 + 16 * (n))	/* the same for a station of 160 MHz: only the words of 80 and 160 MHz are its own */
#define MAP_VHT_LONG(n)	(RATE_MAPS + 0x168 + 4 * (n))	/* those given with the long guard interval, any width */
#define MAP_VHT_SHORT(n)	(RATE_MAPS + 0x174 + 4 * (n))	/* those given with the short one too */
#define MAP_LOW_THREE	(RATE_MAPS + 0x180)	/* two words, 20 and 40 MHz: the HT MCS that go below the VHT rates of a station of three streams */
#define MAP_LOW_TWO	(RATE_MAPS + 0x188)	/* the same with two */
#define MAP_STREAMS_160(n)	(RATE_MAPS + 0x190 + 12 * (n))	/* [streams of the station]: the VHT MCS worth using with n + 1 streams, 160 MHz */
#define MAP_STREAMS(n)	(RATE_MAPS + 0x1B4 + 12 * (n))	/* the same, 80 MHz or less */
#define MAP_HT_LONG	(RATE_MAPS + 0x1D8)	/* two words, 20 and 40 MHz: the HT MCS given with the long guard interval */
#define MAP_HT_SHORT	(RATE_MAPS + 0x1E0)	/* those given with the short one too */

/* the VHT capabilities of the station s */
static inline uint32_t vht_caps(uint32_t s)
{
	return (0x3F & ~u32(s + ASSOC_PEER + PEER_VHT_RATES)) != 0 ? u32(s + ASSOC_PEER + PEER_VHT_CAPS) : 0;
}

static inline uint32_t bfi7(uint32_t w, uint32_t v)
{
	return (w & ~(0x7Fu << 8)) | ((v & 0x7F) << 8);
}

/* stock 0x40B44: the rates that the station of the record p (RCT) may be sent at, m = the chains in use, 1 to 3 (else nothing and 0). What the station
 * receives (PEER) meets what the interface announces and the maps
 * of RATE_MAPS, which say what is worth using for this many chains and at this width. RCT_RATES then holds them in the order of the data they bring
 * (RATE_GOODPUT_, then the speed itself), RCT_LAST the index of the best one:
 * - the legacy rates common to both, not under RATE_FLOOR: three at most for a HT station, none for a VHT one, and no 6 nor 9 Mbit/s for one that has 11;
 * - the HT ones, with the long guard interval, and with the short one if RATE_GUARD is 3; for a VHT station a few of them only, made VHT at the end;
 * - for a HT station at 40 MHz, its best rate of 20 MHz: it is also RCT_LOWEST when a signal has no rate of its own;
 * - the VHT ones at the width of the station, for one of 160 MHz those of 80 too, with 1 to 3 streams; some are left out for being slower than a neighbour,
 *   unless RATE_KEEP_ALL; MCS 9, and 7 at 160 MHz, with the short guard interval only;
 * - if RATE_GUARD is 3 and the best one is HT, the same with the short guard interval.
 * RCT_LOWEST and the next four bytes: the index of the rate made for each signal of SIGNAL_RATES. Returns 1. */
uint32_t os_rates_plan(uint32_t p, uint32_t m)
{
	uint32_t r5 = 0, vht_seen = 0, streams = 0, r8, floor_kbps, vht, f, idx, sta, i, ci, nxt, nb, t, x;
	uint32_t our_ht = 0xFFFFFFFF, our_legacy = 0xFFFF, legacy, ht, width, column, map20, map40, bss, elements, lowest = 0xFF, ht_seen = 0, both, kbps, band, guard;
	uint32_t allowed[2] = {0, 0};
	uint16_t mcs[4], our_mcs[4];

	mcs[0] = R16(MCS_MAPS);
	mcs[1] = R16(MCS_MAPS + 2);
	mcs[2] = R16(MCS_MAPS + 4);
	mcs[3] = R16(MCS_MAPS + 6);
	our_mcs[0] = R16(MCS_MAPS + 8);
	our_mcs[1] = R16(MCS_MAPS + 10);
	our_mcs[2] = R16(MCS_MAPS + 12);
	our_mcs[3] = R16(MCS_MAPS + 14);
	column = os_rate_map_column();
	if (column > 1 || m > 3 || m == 0)
		return 0;
	idx = R32(p + RCT_STATION);
	sta = STA(idx);
	bss = R8(sta + ASSOC_BSS);
	map20 = R32(MAP_HT(m, column));
	map40 = R32(MAP_HT(m, column) + 4);
	elements = R32(BCN_ELEMENTS) + BEL_SIZE * bss;
	width = os_sta_width(idx & 0xFFFF);
	legacy = os_sta_legacy_rates(idx & 0xFFFF);
	ht = os_sta_ht_rates(idx & 0xFFFF);
	if (bss < 0x10) {
		uint8_t buf[0x108];
		uint32_t ie = BCN_RATES, more = BCN_RATES_MORE, fb, n, k;

		zfill((uint32_t)(uintptr_t)buf, 0x108);
		n = R8(ie + IE_BYTES);
		for (k = 0; k < n; k++)
			buf[k] = R8(ie + IE_BODY + k);
		fb = n;
		if (more != 0) {
			n = R8(more + IE_BYTES);
			for (k = 0; k < n; k++)
				buf[fb + k] = R8(more + IE_BODY + k);
		}
		t = 0;
		for (i = 0; i < 14; i++) {
			x = buf[i] & 0x7F;
			if (R16(RATE_LEGACY_BITS) != 0xFF) {
				k = 0;
				do {
					if (R16(RATE_LEGACY_BITS + 4 * k) == x)
						t |= R16(RATE_LEGACY_BITS + 4 * k + 2);
					k++;
				} while (R16(RATE_LEGACY_BITS + 4 * k) != 0xFF);
			}
		}
		our_legacy = t & 0xFFFF;
		if (u32(BCN_MODE) >= 4)	/* a whole word, as in the stock: the bytes behind BCN_MODE are not 0 (BCN_ADMISSION), so this is always so */
			os_memcpy((uint8_t *)&our_ht, (const uint8_t *)(uintptr_t)(elements + BEL_HT_RATES), 4);
	}
	vht = vht_caps(sta);
	f = 0xFFFF;
	if (vht != 0) {
		f = R8(sta + ASSOC_PEER + PEER_VHT_RATES) | R32(sta + ASSOC_PEER + PEER_VHT_RATES_1) << 8;
		if ((0x30 & ~f) != 0)
			streams = 2;
		else if ((0xC & ~f) != 0)
			streams = 1;
		if (m == 2) {
			if (streams == 2)
				streams = 1;
		} else if (m == 1) {
			if (streams > 1)
				streams = 0;
		}
	}
	for (i = 0; i < 3; i++) {
		t = f & 3;
		mcs[i] = t == 0 ? 0xFF : t == 1 ? 0x1FF : t == 2 ? 0x3FF : 0;
		f >>= 2;
	}
	if (bss < 0x10 && u32(BCN_MODE) >= 0x10) {
		f = R8(elements + BEL_VHT_RATES) | R8(elements + BEL_VHT_RATES_1) << 8 | R8(elements + BEL_VHT_RATES_2) << 16 | (uint32_t)R8(elements + BEL_VHT_RATES_3) << 24;
		for (i = 0; i < 3; i++) {
			t = f & 3;
			our_mcs[i] = t == 0 ? 0xFF : t == 1 ? 0x1FF : t == 2 ? 0x3FF : 0;
			f >>= 2;
		}
	}
	band = R32(CUR_BAND);
	if (band == 1 && (width == 1 || width == 4)) {
		if (m == 2) {
			map20 = 0x206;
			map40 = 0xFE00;
		} else if (m == 3) {
			map20 = 0x206;
			map40 = 0xE0FE00;
		}
	}
	if ((ht & ~0xFFu) == 0) {
		map20 = 0x1E;
		map40 = 0xFC;
	}
	if (band == 1)
		legacy &= ~0xFu;
	if (ht != 0)
		legacy &= band == 1 ? 0xE0u : 7u;
	t = ht & our_ht;
	allowed[0] = t & map20;
	if (width == 0)
		allowed[0] |= t & map40;
	else
		allowed[1] = t & map40;
	if (vht == 0 && (allowed[0] | allowed[1]) == 0)
		allowed[width != 0] = t;
	if (R8(RATE_FLOOR_KIND) == 0)
		floor_kbps = R32(RATE_GOODPUT_LEGACY + 4 * R8(RATE_FLOOR));
	else
		floor_kbps = R32(RATE_GOODPUT_HT + 8 * R8(RATE_FLOOR) + 4 * width);
	if (vht != 0) {
		if (streams == 0 || m == 1) {
			allowed[0] = 0xE;
			allowed[1] = 0x1C;
		} else if (streams == 1 || m == 2) {
			allowed[0] = R32(MAP_LOW_TWO);
			allowed[1] = R32(MAP_LOW_TWO + 4);
		} else {
			allowed[0] = R32(MAP_LOW_THREE);
			allowed[1] = R32(MAP_LOW_THREE + 4);
		}
		legacy = 0;
	}
	os_memset_std((uint8_t *)(uintptr_t)(p + RCT_RATES), 0, 58 * RCE_SIZE);
	both = legacy & our_legacy;
	R32(p + RCT_LAST) = 0xFF;
	for (ci = 0; ci < 0xE; ci++) {
		uint32_t phy_kbps = 0, r1;

		if (R32(RATE_GOODPUT_LEGACY + 4 * ci) < floor_kbps)
			continue;
		if (ci == 5 || ci == 6) {
			if (legacy & 8)
				ci = 7;
		}
		if (!(both & (1u << ci)))
			continue;
		r8 = 0;
		kbps = R32(RATE_GOODPUT_LEGACY + 4 * ci);
		nb = R8(p + RCT_LAST);
		if (nb == 0x39)
			continue;
		nxt = nb == 0xFF ? 0 : (nb + 1) & 0xFF;
		os_rate_word_build(RCT_RATE(p, nxt), 0, ci, 0, R16(p + RCT_STATION));
		R8(RCT_RATE(p, nxt) + RCE_NUMBER) = nxt;
		r1 = nxt;
		while (r1 != 0) {
			uint32_t e = p + RCE_SIZE * r1, w = R32(e + RCT_RATES + RCE_WORD - RCE_SIZE), ipv, a, b, sl, ip2, r2n, r3n;	/* the rate r1 - 1 */

			if ((w & 3) == 1) {
				ipv = R32(RATE_GOODPUT_HT + 8 * ((w >> 8) & 0x7F) + 4 * ((w >> 4) & 3));
				r8 = 0;
			} else if ((w & 3) == 2) {
				a = (w >> 8) & 0x7F;
				b = ((w >> 4) & 3) * 3 + ((a >> 4) & 3);
				a = ((w >> 6) & 1) + 2 * ((a & 0xF) + 10 * b);
				r8 = R32(RATE_KBPS_VHT + 4 * a);
				ipv = R32(RATE_GOODPUT_VHT + 4 * a);
			} else {
				ipv = R32(RATE_GOODPUT_LEGACY + 4 * ((w >> 8) & 0x7F));
			}
			if (!(ipv > kbps || phy_kbps < r8))
				break;
			r2n = R32(e + RCT_RATES + RCE_NUMBER - RCE_SIZE);
			sl = R32(e + RCT_RATES + RCE_WORD);
			ip2 = R32(e + RCT_RATES + RCE_NUMBER);
			r3n = w;
			R32(e + RCT_RATES + RCE_WORD) = r3n;
			R32(e + RCT_RATES + RCE_NUMBER) = r2n;
			R32(e + RCT_RATES + RCE_WORD - RCE_SIZE) = sl;
			R32(e + RCT_RATES + RCE_NUMBER - RCE_SIZE) = ip2;
			R8(e + RCT_RATES + RCE_NUMBER) = r1;
			R8(e + RCT_RATES + RCE_NUMBER - RCE_SIZE) = r1 - 1;
			r1 = (r1 - 1) & 0xFF;
		}
		R32(p + RCT_LAST) = nxt;
	}
	{
		uint32_t top = width <= 1 ? width : 1;

		for (ci = 0; ci < 0x18; ci++) {
			uint32_t fb = RATE_GOODPUT_HT + 8 * ci, mask = 1u << ci;

			for (r8 = 0; r8 <= top; r8++) {
				uint32_t map;

				if (R32(fb + 4 * r8) < floor_kbps)
					continue;
				if (!(allowed[r8] & mask))
					continue;
				map = MAP_HT_LONG + 4 * r8;
				if ((R32(map) >> ci) & 1) {
					r5 = os_rate_enter_new(p, 1, ci, r8, 0) & 0xFF;
					if (r5 == 0xFF)
						break;
					if (ht_seen == 0) {
						ht_seen = 1;
						R32(p + RCT_HT_INDEX) = r5;
					}
					if (R8(p + RCT_HT_FIRST) == 0xFF && R32(fb + 4 * r8) != 0)
						R8(p + RCT_HT_FIRST) = r5;
				}
				if (R32(RATE_GUARD) == 3 && ((R32(map + (MAP_HT_SHORT - MAP_HT_LONG)) >> ci) & 1)) {
					r5 = os_rate_enter_new(p, 1, ci, r8, 0) & 0xFF;
					if (r5 == 0xFF)
						break;
					R32(RCT_RATE(p, r5) + RCE_WORD) |= 0x40;
				}
			}
		}
	}
	if ((width == 1 || width == 4 || width == 5) && vht_caps(sta) == 0) {
		int b;

		for (b = 23; b >= 0; b--) {
			if ((allowed[0] >> b) & 1)
				break;
		}
		if (b >= 0) {
			r5 = os_rate_enter_new(p, 1, b, 0, 0) & 0xFF;
			lowest = r5 != 0xFF ? r5 : R8(p + RCT_LAST);
		}
	}
	for (i = 0; i < 10; i++) {
		uint32_t bit = 1u << i;

		for (r8 = 0; r8 < 3; r8++) {
			uint32_t w2, w1, val, is_160;

			if (width == 5) {
				w2 = 3;
				w1 = 2;
			} else if (width == 4) {
				w2 = 2;
				w1 = 2;
			} else {
				w2 = width;
				w1 = width;
			}
			is_160 = w2 == 3;
			for (;;) {
				if (is_160) {
					val = R32(MAP_STREAMS_160(r8) + 4 * streams) & our_mcs[r8];
					val &= mcs[r8] & R32(MAP_VHT_160(r8) + 8 * column + 4 * w1);
					if (!(bit & val))
						goto next_width;
					goto wide;
				}
				val = R32(MAP_STREAMS(r8) + 4 * streams) & our_mcs[r8];
				val &= mcs[r8] & R32(MAP_VHT(r8) + 12 * column + 4 * w1);
				if (!(bit & val))
					goto next_width;
				if (w1 == 2 && i == 9)
					goto no_mcs_9;
				goto long_guard;
wide:
				if (R32(RATE_KEEP_ALL) == 0) {
					if (streams == 2) {
						if (w1 == 2)
							goto mcs_9;
						if (i == 4) {
							if (r8 == 1)
								goto next_width;
						} else if (i == 2 && r8 == 0) {
							goto next_width;
						}
					} else if (streams == 1 && r8 == 1 && w1 == 2) {
						goto next_width;
					}
				}
				if (w1 == 3) {
					if (i == 7 || i == 9) {
						if (R32(RATE_GUARD) != 2)
							goto wide_first;
					}
				} else if (w1 == 2) {
mcs_9:
					if (i == 9 && R32(RATE_GUARD) != 2)
						goto wide_first;
				}
				if (!((R32(MAP_VHT_LONG(r8)) >> i) & 1))
					goto wide_first;
				r5 = os_rate_enter_new(p, 2, (i | r8 << 4) & 0xFF, w1, 0) & 0xFF;
				if (r5 == 0xFF)
					goto next_streams;
wide_first:
				if (vht_seen == 0) {
					vht_seen = 1;
					R32(p + RCT_VHT_INDEX) = r5;
				}
				goto short_guard;
no_mcs_9:
				if (R32(RATE_GUARD) != 2)
					goto first;
long_guard:
				if (!((R32(MAP_VHT_LONG(r8)) >> i) & 1))
					goto first;
				r5 = os_rate_enter_new(p, 2, (i | r8 << 4) & 0xFF, w1, 0) & 0xFF;
				if (r5 == 0xFF)
					goto next_streams;
first:
				if (vht_seen == 0) {
					vht_seen = 1;
					R32(p + RCT_VHT_INDEX) = r5;
				}
short_guard:
				if (R32(RATE_GUARD) != 3)
					goto next_width;
				if (!os_sta_short_gi(idx & 0xFFFF, w1 == 3 ? 5 : w1 == 2 ? 4 : w1))
					goto next_width;
				if (!((R32(MAP_VHT_SHORT(r8)) >> i) & 1))
					goto next_width;
				r5 = os_rate_enter_new(p, 2, (i | r8 << 4) & 0xFF, w1, 1) & 0xFF;
				if (r5 == 0xFF)
					goto next_streams;
				R32(RCT_RATE(p, r5) + RCE_WORD) |= 0x40;
next_width:
				w1 = (w1 + 1) & 0xFF;
				if (w1 > w2)
					break;
			}
next_streams:
			;
		}
	}
	guard = R32(RATE_GUARD);
	nb = R8(p + RCT_LAST);
	if (guard == 3 && nb != 0xFF) {
		t = R32(p + (((nb + 1) & 0xFF) << 3) + RCT_RATES + RCE_WORD - RCE_SIZE);	/* the rate nb, the best one */
		if ((t & 3) == 1) {
			uint32_t g = (t >> 4) & 3, c = (t >> 8) & 0x7F, q;

			if (os_sta_short_gi(idx & 0xFFFF, g == 3 ? 5 : g == 2 ? 4 : g)) {
				q = os_rate_enter_new(p, 1, c, g, 1) & 0xFF;
				R32(RCT_RATE(p, q) + RCE_WORD) |= 0x40;
			}
		}
	}
	nb = R8(p + RCT_LAST);
	for (i = 0; i < 5; i++) {
		if (ht == 0)
			t = (legacy >> 5) ? R8(SIGNAL_RATES + 4 * i + 2) : R8(SIGNAL_RATES + 4 * i + 1);
		else
			t = R8(SIGNAL_RATES + 4 * i + 3);
		if (t == 0xFF) {
			if (lowest != 0xFF)
				R8(p + RCT_LOWEST + i) = lowest;
		} else {
			int32_t c;

			for (c = (int32_t)(nb & 0xFF); c >= 0; c--) {
				if (t == ((R16(RCT_RATE(p, c) + RCE_WORD) >> 8) & 0x7F)) {
					R8(p + RCT_LOWEST + i) = c;
					break;
				}
			}
		}
	}
	if (vht_caps(sta) != 0) {
		for (i = 0; R32(p + RCT_LAST) != 0;) {
			uint32_t e = p + RCE_SIZE * i, w = R32(e + RCT_RATES + RCE_WORD);

			if ((w & 3) != 1)
				break;
			w = (w & ~3u) + 2;
			t = (w >> 8) & 0x7F;
			R32(e + RCT_RATES + RCE_WORD) = w;
			if (t - 8 < 8) {
				R32(e + RCT_RATES + RCE_WORD) = bfi7(w, ((w >> 8) & 7) | 0x10);
			} else if (t >= 0x10) {
				R32(e + RCT_RATES + RCE_WORD) = bfi7(w, ((w >> 8) & 7) | 0x20);
			}
			i++;
			if (!(R32(p + RCT_LAST) > i))
				break;
		}
	}
	if (R8(p + RCT_LOWEST) == 0xFF)
		R8(p + RCT_LOWEST) = 0;
	return 1;
}
