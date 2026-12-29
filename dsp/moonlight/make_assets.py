#!/usr/bin/env python3
"""Rebuilds the binaries in assets/ that hold programs and tables for the radio's DSP, from this repository's sources, and compares them with the ones committed.

  python3 dsp/moonlight/make_assets.py [--write] [--only=dsp|tables] [--models=DIR]

--write: put them into assets/ (else they are only compared). --only: `dsp` needs Linux and a C compiler (CC, else cc), `tables` needs numpy and scipy.
--models: a folder with ml_model.so and ml_model40.so already built (for a Linux without a compiler).
SPDX-License-Identifier: AGPL-3.0-or-later"""
import ctypes, os, struct, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__)); TOP = os.path.dirname(os.path.dirname(HERE)); ASSETS = os.path.join(TOP, "assets"); OUT = os.path.join(HERE, "build")
opt = dict(x[2:].split("=", 1) if "=" in x else (x[2:], "1") for x in sys.argv[1:] if x.startswith("--"))
bad = 0


def compare(name, new):
    global bad
    old = open(os.path.join(ASSETS, name), "rb").read()
    same = new == old or (name == "ml_tables.bin" and close(new, old))
    print(f"{name:20s} {len(new):7d} bytes, {'as committed' if same else 'NOT as committed'}", flush=True)
    if "write" in opt and not same: open(os.path.join(ASSETS, name), "wb").write(new)
    bad += not same


def close(new, old):
    """The tables' samples are floats: another version of numpy may round the last place differently. The bits must be the same."""
    import numpy as np
    n = 4 + (1552 + 1024) * 8
    if len(new) != len(old) or new[:4] != old[:4] or new[n:] != old[n:]: return False
    a, b = (np.frombuffer(x[4:n], "<f4") for x in (new, old))
    return float(np.abs(a - b).max()) < 1e-5 * float(np.abs(b).max())


def models():
    """The C model of the DSP's work (ml_bank.c) as libraries, for the generators' own checks and the tables they take from it."""
    if "models" in opt: return opt["models"]
    os.makedirs(OUT, exist_ok=True)
    src = [os.path.join(HERE, x) for x in ("moonlight_rx.c", "ml_bank.c", "ml_bank_run.c")] + [os.path.join(TOP, "service", "ar8030_ldpc.c")]
    for name, more in (("ml_model.so", []), ("ml_model40.so", ["-DML_40MHZ"])):
        subprocess.run([os.environ.get("CC", "cc"), "-std=gnu11", "-O3", "-ffast-math", "-shared", "-fPIC", "-D_GNU_SOURCE", "-I" + os.path.join(TOP, "include"), *more, *src, "-lm", "-o", os.path.join(OUT, name)], check=True)
    return OUT


def rate(m, lib, bits):
    """For 2, 4 or 6 bits a tone: the cells (which soft value goes where in a pair of code words), and the places in the DSP's memory where the pair job puts its values."""
    kind = {b: (b % (bits // 2), b // (bits // 2)) for b in range(bits)}           # a tone's bit -> (0 sign, 1 size, 2 inner size; 0 I, 1 Q)
    smap = (ctypes.c_uint32 * (8 * bits * m.N))(); pairs = 4 * bits
    assert lib.ar8030_interleaver_wide(20, {2: 3, 4: 6, 6: 10}[bits], smap) == 2 * pairs
    odd = {}
    for frm in range(2 * pairs * m.N): odd.setdefault(smap[frm] % bits, set()).add(frm & 1)
    assert all(len(v) == 1 for v in odd.values()), "a bit serves both odd and even places"
    free = {0: [0, 1, 2], 1: [3, 4, 5]}; place = {b: m.block(b) for b in range(6)} if bits == 6 else {}
    if not place:
        for b in range(bits): place[b] = free[next(iter(odd[b])) ^ (next(iter(odd[0])) if m.block(0) == 0 else 0)].pop(0)
    used = {kind[b]: place[b] for b in range(bits)}; rest = [x for x in range(6) if x not in used.values()]
    where = {(k, c): used.get((k, c)) if (k, c) in used else rest.pop(0) for k in range(3) for c in range(2)}
    first = struct.unpack(f"<{24 * 32}I", m.desc()); desc = b""
    for p in range(24):
        w = list(first[32 * p:32 * p + 32]); sym = (2 * p) % 12
        for s in range(2):
            for k in range(3):
                for c in range(2): w[14 + 6 * s + 2 * k + c] = m.PLANES + (6 * where[(k, c)] + (sym + s) % 6) * m.ROW
        desc += struct.pack("<32I", *w)
    turn = (ctypes.c_int * 24)(); lib.ar8030_ldpc_turns(0, turn); tones = m.data_tones(); whole = 12 * 1536 * bits; tab = [0] * (pairs * 1152)
    for p in range(pairs):
        for i in range(m.N):
            frm = p * m.N + i // m.Z * m.Z + (i % m.Z + turn[i // m.Z]) % m.Z; at = smap[frm]; s, j, b = at // (1536 * bits), at // bits % 1536, at % bits
            assert smap[frm + pairs * m.N] == (at + whole // 2) % whole and (place[b] >= 3) == bool(~frm & 1)
            tab[p * 1152 + i // 32 * 16 + i % 16] |= (((place[b] % 3 * 6 + s % 6) * m.T + tones[m.pattern_of_sym(s)][j]) | (s // 6) << 15) << (i % 32 // 16 * 16)
    return struct.pack(f"<{len(tab)}I", *tab), desc


def dsp():
    where = models(); ceva = os.path.join(TOP, "dsp", "ceva"); os.makedirs(OUT, exist_ok=True)
    build = [sys.executable, os.path.join(HERE, "ml_dsp_build.py"), ceva]
    subprocess.run([*build, "--wide", "--out=" + OUT, "--model=" + os.path.join(where, "ml_model40.so")], check=True)      # (a run of its own: the mode is set as the module loads)
    compare("ml_burst4w.bin", open(os.path.join(OUT, "ml_burst4w.bin"), "rb").read())
    sys.path.insert(0, HERE)
    import ml_dsp_build as m
    m.setup(ceva); lib = m.model(os.path.join(where, "ml_model.so")); first = m.base.build(); boot, image, *_ = m.build(lib, first[1])
    compare("fpvos_dsp_boot.bin", first[0]); compare("fpvos_dsp.bin", first[1]); compare("ml_burst_boot.bin", boot); compare("ml_burst4.bin", image)
    descs = b""
    for bits, name in ((6, ""), (4, "_qam16"), (2, "_qpsk")):
        cells, desc = rate(m, lib, bits); compare(f"ml_cells{name}.bin", cells); descs += desc
    compare("ml_desc.bin", descs)


def tables():
    os.makedirs(OUT, exist_ok=True); p = os.path.join(OUT, "ml_tables.bin")
    subprocess.run([sys.executable, os.path.join(HERE, "ml_tables.py"), p, "--check"], check=True); compare("ml_tables.bin", open(p, "rb").read())


if opt.get("only", "dsp") == "dsp": dsp()
if opt.get("only", "tables") == "tables": tables()
sys.exit(1 if bad and "write" not in opt else 0)
