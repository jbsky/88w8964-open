#!/usr/bin/env python3
"""gendata.py - the tables of the firmware that a rule gives (88W8964): rates, slots of the rate table, channels, sines.

  gendata.py --inject IN.bin OUT.bin    write every table in IN.bin, CRCs recomputed (tools/flat.py)
  gendata.py                            list them

Each function of TABLES returns (address, bytes).  The bytes come from the 802.11 definitions; where the original firmware is off the rule, the exception
is named (..._QUIRKS) and kept.

Tables
  0x46AC8  4096 B  cos/sin Q15: 1024 pairs (cos, sin) of 2*pi*k/1024, rounded, saturated to +-32767.
  0x489EC 35840 B  VHT rate slots  (1120 x 32 B)  \\ the three tables of os_rate_entry (os/sta_objects.c):
  0x515EC 14464 B  HT rate slots   (452 x 32 B)    > one slot per request word x, at the address that
  0x54E6C  2080 B  legacy slots    (65 x 32 B)    /  function computes from x.
  0x55878  1396 B  rate groups of os_rate_lists_3f844 (os/cmd_reply.c): two tables of 39 list pointers,
                   T0 (byte 0x468EB == 1) then T1, then the 78 lists (u16 count, then u16 rate codes).
                   Not 802.11: Marvell's grouping of the rate codes by modulation class, rewritten as a
                   rule plus RATE_QUIRKS (three stock words off the rule, kept for identity).
  0x44B68  1000 B  {freq x 10 (MHz), channel} words of os_nearest (os/util.c), 125 pairs in CHANNELS order
                   (the stock order: sorted up to 5905 MHz, then the 4.9 GHz public-safety plan, unsorted).
                   2.4 GHz 2407 + 5c (c 14: 2484), 4.9 GHz Japan 4000 + 5c, 5 GHz 5000 + 5c, public safety
                   4942.5 / 4945 / 4950 + 5 (c - first) for 201-210 / 211-219 / 220-226.
  0x4446A   226 B  {MHz, channel} u16 of os_key_lookup (os/fields.c): 56 pairs in KEY_CHANNELS order, then u16 0;
                   band '49' (channels 20-26) is 4850 + 5c.
  0x44FAA   256 B  channel -> row byte (0xFF none) and 0x450C6 232 B row -> freq x 10 (u16), os/chan_tune.c:
  0x450C6          116 rows in ROWS order (Marvell's, rows appended over time); row 55 (channel 130) has no
                   channel byte pointing to it.
  0x5568C   480 B  DSSS / CCK slots (RATE_ALT of os/tx_build.c, 15 x 32 B): x = r << 8 | short << 15 | f4 << 4,
                   n = 2, 4, 11, 22 (1, 2, 5.5, 11 Mb/s in 500 kb/s); for f4 = 0, 1, r = 0..3, short first, except
                   (f4 0, r 0, short) which is DSSS_SLOT behind the legacy table.  w0 = 0x0F010000 | x,
                   w1 = 0x20000000, w2 = floor(2^33 / n) - 1, w4 = n << 16, w6 = (short ? 96 : 192) << 16.
  0x563EC   308 B  NDBPS (u16) of os_ht_time / 36c8 (os/util.c): HT MCS 0-31 at 20 then 40 MHz, then
                   VHT [bw 20/40/80][nss 1-3][mcs 0-9]; 0 for the combinations 802.11ac excludes (VHT_INVALID),
                   one stock word off (NDBPS_QUIRKS: VHT 20 MHz nss 1 MCS8 = 314, not 312).
  0x47B20   528 B  HT rates in kb/s (u32) of os_rate_speed type 1 (os/util.c): 33 rows, MCS 0-32, of
                   {20 MHz long GI, 20 short, 40 long, 40 short}; long = NDBPS x 250, short = floor(NDBPS x 1000 / 3.6);
                   rows 24-32 (4 streams, MCS32) are 0.  Nine stock words off the rule (HT_KBPS_QUIRKS: 20 MHz
                   values Marvell rounded to 100, two of them mistyped, 173000 and 175000).
  0x47D30   960 B  VHT rates in kb/s (u32) of os_rate_speed type 2, os_sort_* (os/chan_records.c, os/sta_plan.c):
                   [bw 20/40/80/160][nss 1-3][mcs 0-9][long, short GI], the same rates rounded to 100 (half up),
                   0 for VHT_INVALID.
  0x480F0    56 B  legacy rates in kb/s (u32) of os_rate_speed type 0 (os/util.c), by rate index 0-13:
                   LEGACY_KBPS (1, 2, 5.5, 11, 22 PBCC, then the eight OFDM rates), index 13 = 72000 (Marvell's).
  0x55E84    56 B  {rate in 500 kb/s, 1 << index} u16 pairs of os/sta_plan.c for the indexes 0-12, then {0xFF, 0xFF}.
Slot words (x = request word, f4 = x[5:4] bandwidth, b6 = x[6] short GI, b23 = x[23]):
  w0 = 0x0F010000 | x                (bits 16..21 = code, 1 at start, rewritten by os_power_codes_set)
  w1 = 0x20000000, or with b23 0x2C000004 (HT, VHT) / 0x24000004 (legacy)
  w2 = floor(2^36 / n)               n = 2 * NDBPS (bits per 4 us symbol, x2)
  w3 = floor(2^32 * w5 / n) - 1
  w4 = ceil(n * 2^16)                (16.16; only VHT MCS9 at 20 MHz is not an integer)
  w5 = (2 * (16 + 6 * N_ES)) << 16   service + tail bits x2; N_ES = ceil(NDBPS / 2160) VHT,
                                     ceil(NDBPS / 1080) HT, 1 legacy
  w6 = preamble_us << 16 | rate      rate = floor(n / 4) (500 kb/s units), short GI floor(n * 10 / 36);
                                     preamble 20 legacy, 20+8+4+4*N_LTF HT, +4 (SIG-B) VHT
  w7 = 0
"""
import math, os, shutil, sys, tempfile
from fractions import Fraction as F

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flat  # noqa: E402

NSD = {0: 52, 1: 108, 2: 234, 3: 468}                 # data subcarriers per bandwidth 20/40/80/160
MOD = [(1, 1, 2), (2, 1, 2), (2, 3, 4), (4, 1, 2), (4, 3, 4),      # (bits per subcarrier, rate p/q)
       (6, 2, 3), (6, 3, 4), (6, 5, 6), (8, 3, 4), (8, 5, 6)]
NLTF = {1: 1, 2: 2, 3: 4, 4: 4}
LEGACY_MBPS = (6, 9, 12, 18, 24, 36, 48, 54)
VHT, HT, LEG = 0x489EC, 0x515EC, 0x54E6C


def slot_addr(x):
    """stock 0x434C8 (os_rate_entry in os/sta_objects.c): address of the slot of request word x."""
    k, f4, h23 = x & 3, (x >> 4) & 3, (x >> 23) & 1
    lo = (~(x >> 22) & 1) | ((~(x >> 6) & 1) << 1)
    if k == 1:
        ip = (x >> 8) & 0x3F
        idx = lo | ((ip + 8 * (3 * (f4 + 2 * h23))) << 2)
        if (x & 4) and ip < 8:
            idx = (lo | ((ip + (f4 << 3)) << 2)) + 0x180
        if f4 == 1 and ip == 0x20:
            idx = lo + 0x1C0
        return HT + (idx << 5)
    if k == 2:
        t0, f12, ip = f4 + 4 * h23, (x >> 12) & 3, (x >> 8) & 0xF
        idx = lo | ((ip + 2 * (5 * (3 * t0 + f12))) << 2)
        if (x & 4) and not (x & 0x3000):
            idx = (lo | ((ip + 2 * (5 * f4)) << 2)) + 0x3C0
        return VHT + (idx << 5)
    ip = (x >> 8) & 0xF
    if ip >= 5:
        return LEG + ((ip + 8 * (f4 + 4 * h23) - 5) << 5)
    return LEG + ((((~(x >> 15) & 1) | ((ip + 4 * f4) << 1)) + 0x40) << 5)


def slot(x, n, nes, pre, w1hi):
    """the 8 words of one slot; n = 2 * NDBPS (Fraction)."""
    w5 = 2 * (16 + 6 * nes)
    sgi = (x >> 6) & 1
    rate = math.floor(n * 10 / 36) if sgi else math.floor(n / 4)
    w3 = math.floor(F(w5 << 32) / n) - 1
    return [0x0F010000 | x, w1hi if (x >> 23) & 1 else 0x20000000, math.floor(F(1 << 36) / n),
            w3 & 0xFFFFFFFF, math.ceil(n * 65536), w5 << 16, pre << 16 | rate, 0]


def gi_bits():
    """(b6, b22) in the order of the two low index bits (lo = ~b22 | ~b6 << 1)."""
    for lo in range(4):
        yield (lo >> 1) ^ 1, (lo & 1) ^ 1


def ndbps2(bw, mcs, nss):
    b, p, q = MOD[mcs]
    return F(2 * NSD[bw] * b * p * nss, q)


def vht_keys():
    for b6, b22 in gi_bits():
        base = 2 | b6 << 6 | b22 << 22
        for h23 in (0, 1):
            for f4 in range(4):
                for f12 in range(3):
                    for ip in range(10):
                        yield base | f4 << 4 | ip << 8 | f12 << 12 | h23 << 23
        for f4 in range(4):                                    # x & 4: one spatial stream
            for ip in range(10):
                yield base | 4 | f4 << 4 | ip << 8


def ht_keys():
    for b6, b22 in gi_bits():
        base = 1 | b6 << 6 | b22 << 22
        for h23 in (0, 1):
            for f4 in range(2):
                for ip in range(24):
                    yield base | f4 << 4 | ip << 8 | h23 << 23
        for f4 in range(2):                                    # x & 4: one spatial stream
            for ip in range(8):
                yield base | 4 | f4 << 4 | ip << 8
        yield base | 1 << 4 | 0x20 << 8                        # MCS32 (40 MHz duplicate, 6 Mb/s)


def legacy_keys():
    for h23 in (0, 1):
        for f4 in range(4):
            for ip in range(5, 13):
                yield f4 << 4 | ip << 8 | h23 << 23


def table(base, count, keys, words):
    out = bytearray(32 * count)
    seen = set()
    for x in keys:
        a = slot_addr(x)
        assert base <= a < base + 32 * count and a not in seen, f'key {x:#x} -> {a:#x}'
        seen.add(a)
        out[a - base:a - base + 32] = b''.join(w.to_bytes(4, 'little') for w in words(x))
    assert len(seen) == count, f'{base:#x}: {len(seen)} of {count} slots'
    return base, bytes(out)


def vht_words(x):
    f4, nss, mcs = (x >> 4) & 3, ((x >> 12) & 3) + 1, (x >> 8) & 0xF
    n = ndbps2(f4, mcs, nss)
    return slot(x, n, math.ceil(n / 4320), 20 + 8 + 4 + 4 * NLTF[nss] + 4, 0x2C000004)


def ht_words(x):
    f4, ip = (x >> 4) & 3, (x >> 8) & 0x3F
    if ip == 0x20:
        nss, n = 1, F(48)                                      # MCS32: 48 data subcarriers, BPSK 1/2
    else:
        nss, n = ip // 8 + 1, ndbps2(f4, ip % 8, ip // 8 + 1)
    return slot(x, n, math.ceil(n / 2160), 20 + 8 + 4 + 4 * NLTF[nss], 0x2C000004)


def legacy_words(x):
    return slot(x, F(8 * LEGACY_MBPS[((x >> 8) & 0xF) - 5]), 1, 20, 0x24000004)


DSSS_SLOT = (0x0F018000, 0x20000000, 0xFFFFFFFF, 0, 0x20000, 0, 0x600000, 0)   # x = 0x8000, the only DSSS slot


def legacy_table():
    base, out = table(LEG, 64, legacy_keys(), legacy_words)
    a = slot_addr(0x8000) - LEG
    assert a == len(out)
    return base, out + b''.join(w.to_bytes(4, 'little') for w in DSSS_SLOT)


def cos_sin():
    out = bytearray()
    for k in range(1024):
        for v in (math.cos(2 * math.pi * k / 1024), math.sin(2 * math.pi * k / 1024)):
            q = max(-32767, min(32767, round(32768 * v)))
            out += q.to_bytes(2, 'little', signed=True)
    return 0x46AC8, bytes(out)


# rate code = index << 8 | mode; mode 0x00 legacy, 0x01 HT, 0x02 VHT, 0x05 / 0x06 (extra lists), | bw << 4;
# VHT index = nss << 6 | mcs.  Modulation classes: mcs 0-3 (up to 16-QAM 1/2), 4, 5-7, 8-9 (256-QAM).
CLASS = ((0, 1, 2, 3), (4,), (5, 6, 7), (8, 9))
RATE_QUIRKS = {(0, 3, 0x0B01): 0x0C01, (0, 12, 0x0B11): 0x0C11, (0, 20, 0x0316): 0x0315}  # (T, list, rule) -> stock
RATE_TAB = 0x55878


def rate_lists(t):
    """the 39 lists of table t (0 = T0: nss 1+2 together, nss 3 apart; 1 = T1: nss 1 apart, nss 2+3 together)."""
    ht = lambda bw, s, c: [(8 * s + m) << 8 | 0x01 | bw for m in CLASS[c]]
    vht = lambda bw, s, c: [(s << 6 | m) << 8 | 0x02 | bw for m in CLASS[c]]
    out = [[0x0500, 0x0600, 0x0700, 0x0800], [0x0900, 0x0A00], [0x0B00, 0x0C00]]
    for bw in (0x00, 0x10, 0x20, 0x30):
        hts = (lambda s, c: ht(bw, s, c) if c < 3 else []) if bw < 0x20 else (lambda s, c: [])
        if t == 0:
            out += [hts(0, c) + hts(1, c) + vht(bw, 0, c) + vht(bw, 1, c) for c in range(4)]
            out += [(sum((hts(2, c) for c in range(3)), []) if bw < 0x20 else []) + vht(bw, 2, 0)]
            out += [vht(bw, 2, c) for c in (1, 2, 3)]
        else:
            out += [hts(0, c) + vht(bw, 0, c) for c in range(4)]
            out += [hts(1, c) + hts(2, c) + vht(bw, 1, c) + vht(bw, 2, c) for c in range(4)]
        ext = [m << 8 | 0x05 | bw for m in range(8)] if bw < 0x20 else []
        out += [ext + [m << 8 | 0x06 | bw for m in range(10)]]
    for (q, i, rule), stock in RATE_QUIRKS.items():
        if q == t:
            out[i][out[i].index(rule)] = stock
    return out


def rate_groups():
    lists = [rate_lists(0), rate_lists(1)]
    a, ptr, body = RATE_TAB + 2 * 39 * 4, [], b''
    for ls in lists:
        for l in ls:
            ptr.append(a + len(body))
            body += b''.join(v.to_bytes(2, 'little') for v in [len(l)] + l)
    return RATE_TAB, b''.join(p.to_bytes(4, 'little') for p in ptr) + body


CHANNELS = (('2g', list(range(1, 15))), ('jp', [*range(183, 190), 192, 194, 196]),
            ('5g', [7, 8, 9, 11, 12, 16, *range(34, 65, 2), *range(68, 97, 2), *range(100, 129, 2),
                    *range(132, 145, 2), *range(149, 178, 2), 181]),
            ('ps', [*range(201, 211), *range(211, 220), *range(220, 227)]))   # 130 and 179 not in the stock list


def freq10(band, c):
    if band == '2g':
        return 24840 if c == 14 else 10 * (2407 + 5 * c)
    if band == 'jp':
        return 10 * (4000 + 5 * c)
    if band == '5g':
        return 10 * (5000 + 5 * c)
    first, f0 = (201, 49425) if c <= 210 else ((211, 49450) if c <= 219 else (220, 49500))
    return f0 + 50 * (c - first)


KEY_CHANNELS = (('2g', list(range(1, 15))), ('49', list(range(20, 27))),
                ('5g', [*range(34, 49, 2), *range(52, 65, 4), *range(100, 145, 4), *range(149, 174, 4)]),
                ('jp', [184, 188, 192, 196]))
ROWS = (('5g', [*range(36, 65, 4), *range(100, 141, 4), *range(149, 166, 4)]),
        ('jp', [183, 184, 185, 187, 188, 189, 192, 196]), ('5g', [7, 8, 11, 12, 16]),
        ('5g', [34, 38, 42, 46, 54, 62, 102, 110, 118, 126, 134, 151, 159, 50, 58, 106, 114, 122, 130, 138, 155, 163]),
        ('jp', [190, 191, 193, 194, 195]), ('5g', [142, 144, 169, 171, 173, 175, 177, 181, *range(68, 81, 2),
                                                   *range(84, 97, 2)]),
        ('jp', [186]), ('5g', [167, 82]), ('ps', list(range(201, 227))), ('5g', [9]))
ROW_NO_KEY = 130


def key_table():
    f = lambda b, c: 4850 + 5 * c if b == '49' else freq10(b, c) // 10
    h = [v for b, cs in KEY_CHANNELS for c in cs for v in (f(b, c), c)] + [0]
    return 0x4446A, b''.join(v.to_bytes(2, 'little') for v in h)


def row_list():
    return [(b, c) for b, cs in ROWS for c in cs]


def row_index():
    out = bytearray(b'\xff' * 256)
    for r, (b, c) in enumerate(row_list()):
        if c != ROW_NO_KEY:
            out[c] = r
    return 0x44FAA, bytes(out)


def row_freq():
    return 0x450C6, b''.join(freq10(b, c).to_bytes(2, 'little') for b, c in row_list())


def freq_table():
    w = [v for band, cs in CHANNELS for c in cs for v in (freq10(band, c), c)]
    return 0x44B68, b''.join(v.to_bytes(4, 'little') for v in w)


DSSS_N = (2, 4, 11, 22)


def dsss_table():
    out = b''
    for f4 in (0, 1):
        for r, n in enumerate(DSSS_N):
            for short in (1, 0):
                if (f4, r, short) == (0, 0, 1):
                    continue
                w2 = (2 ** 33 // n) - 1
                w = (0x0F010000 | r << 8 | short << 15 | f4 << 4, 0x20000000, w2, 0, n << 16, 0, (96 if short else 192) << 16, 0)
                out += b''.join(v.to_bytes(4, 'little') for v in w)
    return 0x5568C, out


VHT_INVALID = {(0, 1, 9), (0, 2, 9), (2, 3, 6)}          # (bw, nss, mcs) without an integer N_ES split
NDBPS_QUIRKS = {0x5646C + 2 * 8: 314}


def ndbps_tables():
    v = [ndbps2(bw, m % 8, m // 8 + 1) / 2 for bw in (0, 1) for m in range(32)]
    v += [0 if (bw, s, m) in VHT_INVALID else ndbps2(bw, m, s) / 2 for bw in (0, 1, 2) for s in (1, 2, 3) for m in range(10)]
    out = bytearray()
    for x in v:
        assert x == int(x)
        out += int(x).to_bytes(2, 'little')
    for a, q in NDBPS_QUIRKS.items():
        out[a - 0x563EC:a - 0x563EC + 2] = q.to_bytes(2, 'little')
    return 0x563EC, bytes(out)


def kbps(bw, mcs, nss, sgi):
    """exact rate in kb/s: NDBPS bits per 4 us symbol, 3.6 us with the short guard interval."""
    return ndbps2(bw, mcs, nss) / 2 * 1000 / (F(36, 10) if sgi else 4)


HT_KBPS_QUIRKS = {(2, 1): 21700, (12, 1): 86700, (13, 1): 115600, (15, 1): 144400, (16, 1): 21700,
                  (19, 1): 86700, (21, 1): 173000, (22, 0): 175000, (23, 1): 216700}   # (row, column): stock


def ht_kbps():
    out = bytearray()
    for i in range(33):
        for j, (bw, sgi) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
            v = math.floor(kbps(bw, i % 8, i // 8 + 1, sgi)) if i < 24 else 0
            out += HT_KBPS_QUIRKS.get((i, j), v).to_bytes(4, 'little')
    return 0x47B20, bytes(out)


def vht_kbps():
    out = bytearray()
    for bw in range(4):
        for s in (1, 2, 3):
            for m in range(10):
                for sgi in (0, 1):
                    v = 0 if (bw, s, m) in VHT_INVALID else math.floor(kbps(bw, m, s, sgi) / 100 + F(1, 2)) * 100
                    out += v.to_bytes(4, 'little')
    return 0x47D30, bytes(out)


LEGACY_KBPS = (1000, 2000, 5500, 11000, 22000) + tuple(1000 * m for m in LEGACY_MBPS)   # rate index 0-12


def legacy_kbps():
    v = LEGACY_KBPS + (72000,)
    return 0x480F0, b''.join(r.to_bytes(4, 'little') for r in v)


def legacy_bits():
    out = b''.join((r // 500).to_bytes(2, 'little') + (1 << i).to_bytes(2, 'little') for i, r in enumerate(LEGACY_KBPS))
    return 0x55E84, out + b'\xff\x00\xff\x00'


TABLES = (key_table, freq_table, row_index, row_freq, cos_sin, lambda: table(VHT, 1120, vht_keys(), vht_words),
          lambda: table(HT, 452, ht_keys(), ht_words), legacy_table, dsss_table, rate_groups,
          ndbps_tables, ht_kbps, vht_kbps, legacy_kbps, legacy_bits)


def inject(inp, out):
    """Overwrite every table in the loaded bytes of inp -> out; returns the bytes written."""
    d = tempfile.mkdtemp()
    try:
        flat.split(inp, d)
        reg = {n: bytearray(open(os.path.join(d, n + '.bin'), 'rb').read()) for n in ('itcm', 'd48')}
        spans = flat.loaded(d)
        tot = 0
        for g in TABLES:
            a, b = g()
            if not any(s <= a and a + len(b) <= e for s, e in spans):
                raise SystemExit(f'gendata: table {a:#x}+{len(b)} not inside the loaded blocks')
            nm, base = ('d48', flat.D48) if a >= flat.D48 else ('itcm', 0)
            f, o = reg[nm], a - base
            f[o:o + len(b)] = b
            tot += len(b)
        for n, f in reg.items():
            open(os.path.join(d, n + '.bin'), 'wb').write(bytes(f))
        flat.join(d, out)
    finally:
        shutil.rmtree(d)
    return tot


def main(argv):
    if '--inject' in argv:
        i = argv.index('--inject')
        inp, out = argv[i + 1:i + 3]
        print(f'gendata: {inject(inp, out)} B in {len(TABLES)} tables written to {out}')
        return 0
    for g in TABLES:
        a, b = g()
        print(f'{a:#x} {len(b)}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
