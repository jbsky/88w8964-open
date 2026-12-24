#!/usr/bin/env python3
"""flat.py - lossless split/join of the 88W8964 firmware file.

File = sequence of blocks: 16-byte header (type, addr, len incl. payload CRC as u32 LE,
then CRC32-MPEG2 of the 12 header bytes, big-endian) + payload + CRC32-MPEG2(payload) BE.
Block 0 (addr 0, 508 B + CRC) is the ARM vector area. A type-4 block ends the stream
(length 0, no payload, no payload CRC). Blocks with addr >= 0xD4800000 go to d48.bin,
the others to itcm.bin.

  flat.py split IN.bin OUTDIR   -> itcm.bin, d48.bin, layout.json
  flat.py join OUTDIR OUT.bin   rebuild, recomputing all CRCs
"""
import json, os, struct, sys, zlib

D48 = 0xD4800000
_REV = bytes(int(f'{i:08b}'[::-1], 2) for i in range(256))


def _rev32(v):
    return int(f'{v:032b}'[::-1], 2)


def crc32_mpeg2(data, init=0):
    """CRC-32/MPEG-2: poly=0x04C11DB7, init=0, no reflection, big-endian; zlib's reflected CRC on bit-reversed bytes, without its two inversions."""
    return _rev32(zlib.crc32(bytes(data).translate(_REV), _rev32(init & 0xFFFFFFFF) ^ 0xFFFFFFFF) ^ 0xFFFFFFFF)


def parse(fw):
    """-> (blocks, trailing). blocks = [(type, addr, length)]; payload at running offset."""
    off, out = 0, []
    while off + 16 <= len(fw):
        t, a, l = struct.unpack_from('<III', fw, off)
        if crc32_mpeg2(fw[off:off + 12]) != struct.unpack_from('>I', fw, off + 12)[0]:
            raise ValueError(f"bad header CRC at file offset {off:#x}")
        out.append((t, a, l, off))
        off += 16
        if t == 4:
            break
        if crc32_mpeg2(fw[off:off + l]) != 0:
            raise ValueError(f"bad payload CRC at file offset {off - 16:#x}")
        off += l
    return out, fw[off:]


def split(inp, outdir):
    fw = open(inp, 'rb').read()
    blocks, trailing = parse(fw)
    flats = {'itcm': bytearray(), 'd48': bytearray()}
    lay = []
    for t, a, l, off in blocks:
        ent = {'type': t, 'addr': a, 'length': l}
        if t != 4:
            name = 'd48' if a >= D48 else 'itcm'
            base = D48 if name == 'd48' else 0
            f = flats[name]
            o = a - base
            if len(f) < o + l - 4:
                f.extend(bytes(o + l - 4 - len(f)))
            f[o:o + l - 4] = fw[off + 16:off + 16 + l - 4]
            ent['region'] = name
        lay.append(ent)
    os.makedirs(outdir, exist_ok=True)
    for n, f in flats.items():
        open(os.path.join(outdir, n + '.bin'), 'wb').write(bytes(f))
    json.dump({'blocks': lay, 'trailing': trailing.hex(), 'size': len(fw)},
              open(os.path.join(outdir, 'layout.json'), 'w'), indent=1)


def loaded(outdir):
    """-> [[start, end)] address ranges the blocks of outdir/layout.json load, adjacent blocks merged."""
    lay = json.load(open(os.path.join(outdir, 'layout.json')))
    out = []
    for s, e in sorted((b['addr'], b['addr'] + b['length'] - 4) for b in lay['blocks'] if b['type'] != 4):
        if out and s <= out[-1][1]:
            out[-1][1] = max(out[-1][1], e)
        else:
            out.append([s, e])
    return out


def join(outdir, outp):
    lay = json.load(open(os.path.join(outdir, 'layout.json')))
    flats = {n: open(os.path.join(outdir, n + '.bin'), 'rb').read() for n in ('itcm', 'd48')}
    out = bytearray()
    for b in lay['blocks']:
        hdr = struct.pack('<III', b['type'], b['addr'], b['length'])
        out += hdr + struct.pack('>I', crc32_mpeg2(hdr))
        if b['type'] == 4:
            continue
        base = D48 if b['region'] == 'd48' else 0
        o = b['addr'] - base
        data = flats[b['region']][o:o + b['length'] - 4]
        assert len(data) == b['length'] - 4, "flat too short for block"
        out += data + struct.pack('>I', crc32_mpeg2(data))
    out += bytes.fromhex(lay['trailing'])
    open(outp, 'wb').write(bytes(out))


if __name__ == '__main__':
    if len(sys.argv) != 4 or sys.argv[1] not in ('split', 'join'):
        sys.exit(__doc__)
    (split if sys.argv[1] == 'split' else join)(sys.argv[2], sys.argv[3])
