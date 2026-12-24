#!/usr/bin/env python3
"""os_build.py - compile / assemble one source of os/ to an object (88W8964).

  .c      : arm-none-eabi-gcc -marm -march=armv7-a -Os, freestanding, one section per function; no .data nor .bss (the variables of the firmware
            are reached by their address, os/map.h)
  .S / .s : arm-none-eabi-as -march=armv7-a
$OS_DEFS adds options.  A compile that takes more than $OS_CC_TIMEOUT seconds (default 120) fails.
A .c file may carry flags of its own in a leading comment line `/* OS_CFLAGS: ... */` (first 20 lines)."""
import hashlib
import re
import os
import shutil
import signal
import subprocess

CFLAGS = ['-marm', '-march=armv7-a', '-Os', '-ffreestanding', '-nostdlib', '-fno-builtin',
          '-ffunction-sections', '-fdata-sections', '-fno-if-conversion', '-fno-if-conversion2',
          '-fno-store-merging', '-mno-unaligned-access', '-fno-common', '-fomit-frame-pointer',
          # numbers are addresses here, 0 included; tables stay where the C puts them; a function keeps its body and its calls whatever file it is in
          '-fno-delete-null-pointer-checks', '-fno-jump-tables', '-fno-tree-switch-conversion', '-fno-tree-loop-distribute-patterns',
          '-fno-optimize-sibling-calls', '-fno-inline-small-functions', '-fno-inline-functions', '-fno-ipa-icf',
          '-fno-ipa-ra',        # a call loses r0-r3 and r12, also inside a file: the naked shims do not say what they use
          '-Wall', '-Werror', '-std=gnu11']


def file_flags(src):
    for l in open(src).read().splitlines()[:20]:
        m = re.match(r'^/\* OS_CFLAGS: (.*?) \*/$', l)
        if m:
            return m[1].split()
    return []


GCC_ID = subprocess.run(['arm-none-eabi-gcc', '--version'], capture_output=True).stdout
CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'work', 'objcache')


def build_obj(src, obj, extra=()):
    """compile src to obj; an object already made from the same preprocessed text with the same options is taken from work/objcache"""
    if src.endswith('.c'):
        opts = CFLAGS + os.environ.get('OS_DEFS', '').split() + file_flags(src) + list(extra)
        r = subprocess.run(['arm-none-eabi-gcc'] + opts + ['-E', src], capture_output=True)
        assert r.returncode == 0, f"{src}: {r.stderr.decode()}"
        with open(__file__, 'rb') as f:
            key = hashlib.md5(b'\0'.join([f.read(), GCC_ID, ' '.join(opts).encode(), r.stdout])).hexdigest()
        kept = os.path.join(CACHE, key + '.o')
        if not os.path.exists(kept):
            os.makedirs(CACHE, exist_ok=True)
            tmp = f'{kept}.{os.getpid()}'
            try:
                compile_c(src, tmp, opts)
                os.replace(tmp, kept)           # a failed compile leaves nothing behind
            finally:
                if os.path.exists(tmp):
                    os.remove(tmp)
        shutil.copyfile(kept, obj)
    else:
        subprocess.run(['arm-none-eabi-as', '-march=armv7-a'] +
                       os.environ.get('OS_ASFLAGS', '').split() + ['-o', obj, src], check=True)


def compile_c(src, obj, opts):
    cmd = ['arm-none-eabi-gcc'] + opts + ['-c', src, '-o', obj]
    tmo = int(os.environ.get('OS_CC_TIMEOUT', '120'))
    pr = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
    try:
        _, err = pr.communicate(timeout=tmo)
    except subprocess.TimeoutExpired:
        os.killpg(pr.pid, signal.SIGKILL)       # the whole group: cc1 outlives a killed gcc driver
        pr.communicate()
        raise AssertionError(f"{src}: gcc still running after {tmo} s (OS_CC_TIMEOUT), killed")
    r = subprocess.CompletedProcess(cmd, pr.returncode, '', err)
    assert r.returncode == 0, f"{src}: {r.stderr}"
    h = subprocess.run(['arm-none-eabi-objdump', '-h', obj], check=True,
                       capture_output=True, text=True).stdout
    for l in h.splitlines():
        p = l.split()
        if len(p) > 2 and p[1] in ('.data', '.bss') and int(p[2], 16):
            raise AssertionError(f"{src}: {p[1]} not allowed")


if __name__ == '__main__':
    import sys
    build_obj(sys.argv[1], sys.argv[2])
