#!/usr/bin/env python3
"""link.py - the open functions of a step, compiled and linked at their place in the memory of the 88W8964.

tools/steps.json lists the functions: {"step": {"parent": "another step" or null, "redirect": [{"stock": address, "sym": name, "src": file}], "place": [files],
"defs": [names]}}.  "stock" is the address the function had in the original firmware: a jump to the open one is put there.  The sources of "place" have
sections .named.<address>, written at that address (os/boot.S: the vectors; os/tables.c: the tables of handlers).  "defs" are given to the compiler.

The code is one block (tools/os.ld), in memory the chip leaves free."""
import json
import os
import re
import struct
import subprocess

from os_build import build_obj

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
D48 = 0xD4800000                          # the second memory region of the original image
BASE, LIMIT = 0xD4812000, 0xD4860000      # the free memory behind it: the open code goes there; tools/os.ld LENGTH must agree
MEM = {'OS_HOST_BEACON': 0xD485B000}      # features that keep data at the end of the free memory: where it starts (os/bcn_host.h)
VENEER = bytes.fromhex('04f01fe5')        # e51ff004 ldr pc, [pc, #-4]
TVENEER = bytes.fromhex('dff800f0')       # f8df f000 ldr.w pc, [pc, #0] (Thumb-2, little-endian halfwords)
TNOP = bytes.fromhex('00bf')              # bf00 nop (pads a 2-aligned Thumb veneer so the literal is 4-aligned)
PLACESEC = re.compile(r'\s\.named\.(0x[0-9A-Fa-f]+)\s')


class BuildError(Exception):
    pass


def veneer_len(s, mode):
    """bytes a veneer over the stock entry s occupies: ARM 8; Thumb 8 (4-aligned) or 10 (2-aligned, leading nop)"""
    return 8 if mode == 'arm' or s % 4 == 0 else 10


def veneer_bytes(s, mode, target):
    """the veneer written over the stock function s (mode 'arm' / 'thumb'), jumping to the open ARM code at target.
    ARM       e51ff004 ldr pc,[pc,#-4] ; .word target
    Thumb, s 4-aligned   f8df f000 ldr.w pc,[pc,#0] ; .word target   (literal = Align(s+4,4) = s+4)
    Thumb, s 2-aligned   bf00 nop ; f8df f000 ldr.w pc,[pc,#0] ; .word target   (ldr.w at s+2, PC = s+6, literal s+6, 4-aligned)
    The open code is ARM (4-aligned, bit 0 clear): `ldr pc` interworks (ARMv7 LoadWritePC), a Thumb stock caller that
    entered with `bx`/`blx` returns to its own state through the lr it passed."""
    if mode == 'arm':
        return VENEER + struct.pack('<I', target)
    if target % 4:
        raise BuildError(f"open target {target:#x} of Thumb veneer {s:#x} is not 4-aligned ARM code")
    if s % 2:
        raise BuildError(f"Thumb entry {s:#x} is odd")
    return (TNOP if s % 4 else b'') + TVENEER + struct.pack('<I', target)


def load_steps(path, step, seen=()):
    steps = json.load(open(path))
    if step not in steps:
        raise BuildError(f"unknown step {step!r} in {path}")
    if step in seen:
        raise BuildError(f"parent cycle at step {step!r}")
    st = steps[step]
    out = load_steps(path, st['parent'], seen + (step,)) if st.get('parent') else []
    for r in st['redirect']:
        r = dict(r, stock=int(r['stock'], 0), step=step)
        for o in out:
            if o['stock'] == r['stock'] and (o['sym'], o['src']) != (r['sym'], r['src']):
                raise BuildError(f"stock {r['stock']:#x} redirected twice ({o['sym']} vs {r['sym']})")
        out = [o for o in out if o['stock'] != r['stock']] + [r]
    return out


def load_places(path, step):
    """the sources of the "place" lists of step and of its parents"""
    st = json.load(open(path))[step]
    return (load_places(path, st['parent']) if st.get('parent') else []) + st.get('place', [])


def load_defs(path, step):
    """the compiler options ("defs") of step and of its parents: a feature step changes the code of functions already written, under #ifdef"""
    st = json.load(open(path))[step]
    return (load_defs(path, st['parent']) if st.get('parent') else []) + ['-D' + d for d in st.get('defs', [])]


def load_relays():
    """-> {address: target} of tools/relays.tsv"""
    return {int(a, 0): int(t, 0) for a, t in (l.split() for l in open(os.path.join(HERE, 'relays.tsv')) if not l.startswith('#'))}


def link_places(objs, elf, work):
    """{address: bytes} of the sections .named.<address> of objs, linked against the blob"""
    secs = {}
    for o in objs:
        for m in PLACESEC.finditer(subprocess.run(['arm-none-eabi-readelf', '-SW', o], check=True, capture_output=True, text=True).stdout):
            secs[int(m[1], 16)] = m[1]
    if not secs:
        return {}
    ld, out = os.path.join(work, 'place.ld'), os.path.join(work, 'place.elf')
    open(ld, 'w').write('SECTIONS {\n' + ''.join(f'\t.p{a:x} {a:#x} : {{ *(.named.{n}) }}\n' for a, n in sorted(secs.items())) + '\t/DISCARD/ : { *(*) }\n}\n')
    r = subprocess.run(['arm-none-eabi-ld', '-T', ld, '-R', elf, '-o', out] + objs, capture_output=True, text=True)
    if r.returncode:
        raise BuildError(f"(f) placed sections: link failed:\n{r.stderr}")
    placed = {}
    for a in sorted(secs):
        b = os.path.join(work, 'p.bin')
        subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', '--only-section', f'.p{a:x}', out, b], check=True)
        placed[a] = open(b, 'rb').read()
    return placed


def place_roots(objs):
    """the symbols the placed sections name: --gc-sections must keep them"""
    out = set()
    for o in objs:
        on = False
        for l in subprocess.run(['arm-none-eabi-readelf', '-rW', o], check=True, capture_output=True, text=True).stdout.splitlines():
            if l.startswith('Relocation section'):
                on = "'.rel.named." in l
            elif on and len(l.split()) >= 5 and l.split()[2].startswith('R_ARM'):
                out.add(l.split()[4])
    return sorted(out)


def build_blob(entries, work, places=(), defs=()):
    objs, srcs = [], []
    limit = MEM.get('OS_HOST_BEACON') if '-DOS_HOST_BEACON' in defs else LIMIT
    for e in entries:
        if e['src'] not in srcs:
            srcs.append(e['src'])
    srcs += [p for p in places if p not in srcs]
    for i, src in enumerate(srcs):
        o = os.path.join(work, f'm{i}.o')
        build_obj(os.path.join(ROOT, src), o, extra=['-mlong-calls', '-I' + os.path.join(ROOT, 'os')] + list(defs))
        objs.append(o)
    elf, binf = os.path.join(work, 'blob.elf'), os.path.join(work, 'blob.bin')
    cmd = ['arm-none-eabi-ld', '-T', os.path.join(HERE, 'os.ld'), '--gc-sections', '-e', entries[0]['sym']]
    pobjs = [objs[srcs.index(p)] for p in places]
    for y in [e['sym'] for e in entries] + place_roots(pobjs):
        cmd += ['-u', y]
    r = subprocess.run(cmd + ['-o', elf] + objs, capture_output=True, text=True)
    if r.returncode:
        raise BuildError(f"(c) link failed:\n{r.stderr}")
    sec = subprocess.run(['arm-none-eabi-objdump', '-h', elf], check=True, capture_output=True,
                         text=True).stdout
    for l in sec.splitlines():
        p = l.split()
        if len(p) > 2 and p[1] in ('.data', '.bss') and int(p[2], 16):
            raise BuildError(f"(c) {p[1]} not allowed in the blob")
    subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', '--only-section=.text', elf, binf], check=True)
    blob = open(binf, 'rb').read()
    blob += bytes(-len(blob) % 4)
    nm = subprocess.run(['arm-none-eabi-nm', '-S', '--defined-only', '-n', elf], check=True,
                        capture_output=True, text=True).stdout
    syms = {}
    for l in nm.splitlines():
        p = l.split()
        if len(p) == 4:
            syms[p[3]] = (int(p[0], 16), int(p[1], 16))
        elif len(p) == 3:
            syms.setdefault(p[2], (int(p[0], 16), 0))
    if BASE + len(blob) > limit:
        raise BuildError(f"(c) blob {len(blob):#x} B ends at {BASE + len(blob):#x} > free area end {limit:#x}")
    for e in entries:
        if e['sym'] not in syms:
            raise BuildError(f"(c) entry symbol {e['sym']} not defined by {e['src']}")
        a = syms[e['sym']][0]
        if a % 4 or not BASE <= a < BASE + len(blob):
            raise BuildError(f"(c) {e['sym']} at {a:#x}: not a 4-aligned address inside the blob")
    return blob, syms, link_places(pobjs, elf, work)


def write_map(path, entries, syms, placed, size):
    """the .map of an image: the placed sections, then the symbols of the blob (size bytes) with the stock entry each one replaces, on one line for each"""
    by = {}
    for e in entries:
        by.setdefault(e['sym'], []).append(f"{e['stock']:#x}")
    with open(path, 'w') as f:
        f.write('# sym address size stock_address\n')
        for a, b in sorted(placed.items()):
            f.write(f'# place {a:#x} {len(b):#x}\n')
        for n, (a, sz) in sorted(syms.items(), key=lambda kv: kv[1][0]):
            if BASE <= a < BASE + size:
                f.writelines(f'{n} {a:#x} {sz:#x} {stock}\n' for stock in by.get(n, '-'))
