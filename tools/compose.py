#!/usr/bin/env python3
"""compose.py STEP OUT.bin [--stock STOCK.bin] - the firmware file, written from the sources.

The image starts empty (the trap `udf` in the code areas, zero in the data areas) and receives
  1. the linked code of STEP, the jumps at the addresses the functions had, and the sections with an address of their own (tools/link.py),
  2. the tables a rule gives (tools/gendata.py) and the named ones (named/, tools/named.py),
  3. the microcode of the radio, which stays the vendor's: read from STOCK, its firmware, and checked by sha256 (named/blobs.tsv).
Step 3 is the only use of STOCK.  OUT.map lists the functions."""
import glob
import json
import os
import re
import shutil
import struct
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import flat  # noqa: E402
import gendata  # noqa: E402
import link  # noqa: E402
import named  # noqa: E402

D48, BASE = link.D48, link.BASE
FILL = 0xE7F000F0                                       # ARM `udf`
COMMENT = re.compile(r'/\*.*?\*/|//[^\n]*', re.S)
END = {0: 0x59218, D48: 0xD4810CEC}                     # what the loader is given in each region (the driver's data areas start there)
CODE = ((0x40, 0x443E0), (D48 + 4, 0xD480B8CC))         # areas that hold code: filled with the trap
STEPS = os.path.join(HERE, 'steps.json')


def source_constants():
    """the hexadecimal constants of os/*.c and os/*.h, with or without a U suffix, comments and NAMED tables left out"""
    out = set()
    for f in glob.glob(os.path.join(HERE, '..', 'os', '*.[ch]')):
        t = re.sub(r'NAMED\([^)]*\)[^;]*;', '', COMMENT.sub(' ', open(f).read()))
        out.update(int(v, 16) for v in re.findall(r'\b0x[0-9a-fA-F]+', t))
    return out


def thumb_entries():
    """redirected stock entries called in Thumb state (tools/thumb.tsv)"""
    return {int(l.split()[0], 0) for l in open(os.path.join(HERE, 'thumb.tsv')) if not l.startswith('#')}


def compose(step, out, stock):
    entries = link.load_steps(STEPS, step)
    work = tempfile.mkdtemp()
    try:
        blob, syms, placed = link.build_blob(entries, work, link.load_places(STEPS, step), link.load_defs(STEPS, step))
        mem = {0: bytearray(END[0]), D48: bytearray(BASE - D48)}

        def put(a, b):
            r = D48 if a >= D48 else 0
            assert a - r + len(b) <= len(mem[r]), hex(a)
            mem[r][a - r:a - r + len(b)] = b
        for lo, hi in CODE:
            put(lo, struct.pack('<I', FILL) * ((hi - lo) // 4))
        at = {e['stock']: syms[e['sym']][0] for e in entries}
        used = source_constants()
        for a, t in link.load_relays().items():        # the relays our sources still name, to an open function or to the boot ROM
            if a in used and (t & ~1 in at or t >= 0xFFFF0000):
                put(a, link.VENEER + struct.pack('<I', at.get(t & ~1, t)))
        thumb = thumb_entries()
        for s, t in at.items():
            put(s, link.veneer_bytes(s, 'thumb' if s in thumb else 'arm', t))
        for a, b in placed.items():
            put(a, b)
        blocks = []
        for r, name in ((0, 'itcm'), (D48, 'd48')):
            blocks += [{'type': 1, 'addr': a, 'length': min(508, END[r] - a) + 4, 'region': name} for a in range(r, END[r], 508)]
        blocks += [{'type': 1, 'addr': a, 'length': min(508, BASE + len(blob) - a) + 4, 'region': 'd48'} for a in range(BASE, BASE + len(blob), 508)]
        blocks.append({'type': 4, 'addr': 0, 'length': 0})
        open(os.path.join(work, 'itcm.bin'), 'wb').write(mem[0])
        open(os.path.join(work, 'd48.bin'), 'wb').write(mem[D48] + blob)
        json.dump({'blocks': blocks, 'trailing': ''}, open(os.path.join(work, 'layout.json'), 'w'))
        tmp = os.path.join(work, 'a.bin')
        flat.join(work, tmp)
        gendata.inject(tmp, tmp + '.g')
        named.inject(tmp + '.g', out, stock, False)
        link.write_map(os.path.splitext(out)[0] + '.map', entries, syms, placed, len(blob))
    finally:
        shutil.rmtree(work, ignore_errors=True)


def main(argv):
    if len(argv) < 2 or argv[0].startswith('-'):
        print(__doc__)
        return 2
    compose(argv[0], argv[1], argv[argv.index('--stock') + 1] if '--stock' in argv else named.STOCK)
    print(f'compose: {argv[1]} written, {os.path.getsize(argv[1])} B')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
