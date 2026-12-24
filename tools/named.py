#!/usr/bin/env python3
"""named.py - the tables that no rule gives (registers, calibration, pointers), and the microcode of the radio (88W8964).

  named.py --inject IN.bin OUT.bin [--stock STOCK.bin] [--blob NAME=FILE ...]    write them all in IN.bin, CRCs recomputed (tools/flat.py)
  named.py --spans                                                             one line for each: address, size, kind, name

A table is a C array in the section `.named.<address>` (macro NAMED of named/named.h): in named/*.c, one file for each kind, or in the only os/*.c that
reads it (tools/os.ld keeps it out of the linked code).  named/state.c holds variables with a first value: the same, but not const.  The files give the address, the
size and the values.
named/blobs.tsv gives the address, the size, the sha256 and the name of what stays the vendor's: --inject takes it from STOCK (default
stock/88W8964.bin) and checks it.  --blob NAME=FILE puts the bytes of FILE there instead, followed by zeros up to the size."""
import glob, hashlib, os, re, shutil, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import flat  # noqa: E402

NAMED = os.path.join(ROOT, 'named')
OS = os.path.join(ROOT, 'os')
BLOBS = os.path.join(NAMED, 'blobs.tsv')
STOCK = os.path.join(ROOT, 'stock', '88W8964.bin')
SEC = re.compile(r'^\s*\[\s*\d+\]\s+\.named\.(0x[0-9A-Fa-f]+)\s+\S+\s+[0-9a-f]+\s+[0-9a-f]+\s+([0-9a-f]+)')


def sources():
    """named/*.c, then the os/*.c that keep a NAMED array of their own (a constant read by that file alone)."""
    own = [p for p in sorted(glob.glob(os.path.join(OS, '*.c'))) if 'NAMED(' in open(p).read()]
    return sorted(glob.glob(os.path.join(NAMED, '*.c'))) + own


def tables():
    """-> [(addr, bytes, name)] of every NAMED array (sources()), from the compiled sections."""
    import concurrent.futures
    import os_build
    d = tempfile.mkdtemp()

    def one(job):
        i, src = job
        sub = os.path.join(d, str(i))
        os.mkdir(sub)
        obj = os.path.join(sub, 'a.o')
        subprocess.run(['arm-none-eabi-gcc'] + os_build.CFLAGS + ['-I', NAMED, '-I', OS, '-c', src, '-o', obj], check=True)
        hdr = subprocess.run(['arm-none-eabi-readelf', '-SW', obj], check=True, capture_output=True, text=True).stdout
        for n in re.findall(r'\s\.named\.(\S*)', hdr):
            if not re.fullmatch(r'0x[0-9A-Fa-f]+', n):
                raise SystemExit(f'named: {src}: NAMED({n}): the address itself is wanted there, in hexadecimal: it is the name of the section')
        secs = [m[1] for m in map(SEC.match, hdr.splitlines()) if m and f' .rel.named.{m[1]} ' not in hdr]      # with open functions inside: link.py places it
        sym = subprocess.run(['arm-none-eabi-objdump', '-t', obj], check=True, capture_output=True, text=True).stdout
        names = {f[-3][len('.named.'):]: f[-1] for f in (l.split() for l in sym.splitlines())
                 if len(f) >= 4 and f[-3].startswith('.named.') and 'O' in f}
        args = []
        for a in secs:
            args += ['--dump-section', f'.named.{a}={os.path.join(sub, a)}']
        if args:
            subprocess.run(['arm-none-eabi-objcopy'] + args + [obj, os.path.join(sub, 'x.o')], check=True)
        return [(int(a, 16), open(os.path.join(sub, a), 'rb').read(), names.get(a, '?')) for a in secs]
    try:
        with concurrent.futures.ThreadPoolExecutor(4) as ex:
            out = [t for ts in ex.map(one, enumerate(sources())) for t in ts]
    finally:
        shutil.rmtree(d)
    return sorted(out)


def blobs():
    """-> [(addr, size, sha256, name)] of named/blobs.tsv."""
    out = []
    for l in open(BLOBS):
        if l.strip() and not l.startswith('#'):
            a, n, h, name = l.split('\t')[:4]
            out.append((int(a, 16), int(n), h, name.strip()))
    return out


def stock_blob(stock, a, n, h):
    data = load(stock)
    nm, base = ('d48', flat.D48) if a >= flat.D48 else ('itcm', 0)
    b = bytes(data[nm][a - base:a - base + n])
    if len(b) != n or hashlib.sha256(b).hexdigest() != h:
        raise SystemExit(f'named: blob {a:#x}+{n}: sha256 of {stock} does not match named/blobs.tsv')
    return b


def load(path):
    d = tempfile.mkdtemp()
    try:
        flat.split(path, d)
        return {n: bytearray(open(os.path.join(d, n + '.bin'), 'rb').read()) for n in ('itcm', 'd48')}
    finally:
        shutil.rmtree(d)


def spans():
    return [(a, len(b), 'table', n) for a, b, n in tables()] + [(a, n, 'blob', name) for a, n, _, name in blobs()]


def blob_bytes(stock, a, n, h, name, over):
    """the stock bytes of a blob, or the file over[NAME] padded with NUL to n."""
    k = name.split()[0]
    if k not in over:
        return stock_blob(stock, a, n, h)
    b = open(over[k], 'rb').read()
    if len(b) > n:
        raise SystemExit(f'named: --blob {k}: {len(b)} B do not fit in {n} B')
    return b + bytes(n - len(b))


def inject(inp, out, stock, over=None):
    d = tempfile.mkdtemp()
    try:
        flat.split(inp, d)
        reg = {n: bytearray(open(os.path.join(d, n + '.bin'), 'rb').read()) for n in ('itcm', 'd48')}
        loaded = flat.loaded(d)
        over = dict(over or {})
        bl = blobs()
        unknown = set(over) - {name.split()[0] for *_, name in bl}
        if unknown:
            raise SystemExit(f'named: --blob {", ".join(sorted(unknown))}: no such blob in named/blobs.tsv')
        items = [(a, b) for a, b, _ in tables()] + [(a, blob_bytes(stock, a, n, h, name, over)) for a, n, h, name in bl]
        tot = 0
        for a, b in items:
            if not any(s <= a and a + len(b) <= e for s, e in loaded):
                raise SystemExit(f'named: {a:#x}+{len(b)} not inside the loaded blocks')
            nm, base = ('d48', flat.D48) if a >= flat.D48 else ('itcm', 0)
            reg[nm][a - base:a - base + len(b)] = b
            tot += len(b)
        for n, f in reg.items():
            open(os.path.join(d, n + '.bin'), 'wb').write(bytes(f))
        flat.join(d, out)
    finally:
        shutil.rmtree(d)
    return len(items), tot


def main(argv):
    if '--spans' in argv:
        for a, n, k, name in spans():
            print(f'{a:#x}\t{n}\t{k}\t{name}')
        return 0
    if '--inject' in argv:
        i = argv.index('--inject')
        inp, out = argv[i + 1:i + 3]
        stock = argv[argv.index('--stock') + 1] if '--stock' in argv else STOCK
        over = dict(argv[j + 1].split('=', 1) for j, x in enumerate(argv) if x == '--blob')
        k, n = inject(inp, out, stock, over)
        print(f'named: {n} B in {k} tables and blobs written to {out}')
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
