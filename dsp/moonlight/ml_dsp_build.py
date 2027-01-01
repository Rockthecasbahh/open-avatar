#!/usr/bin/env python3
"""ml_dsp_build.py FPVOS_CEVA_DIR [--out=DIR] [--rows=WIN [--rows-n=N]] [--burst=WIN]

The Moonlight receiver's DSP image: in place of fpvOS's fpvos_burst4.bin, with its loader, mailbox,
magic and its way to and from the 5 MHz program (OP_OTHER), made with fpvOS's assembler, kernels and scheduler. Nothing of the fpvOS tree
is changed. Jobs:

  OP_MEASURE 1  as fpvOS's (two antennas)
  OP_ROW     2  a0 = row r's window in the ring (2048 samples of both antennas, beginning 64 before the end of the prefix), a1 = r | flags << 8,
                a2 = the ring's end, a3 = its size; TURNS and DC as fpvOS's bridge writes them. Flags: 1 the burst's first row (its power sets
                the rows' shift), 2 new turns, 4 the pair job too (odd r, 3..49, the even row before it done). The row (dsp/moonlight/ml_bank.c mb_row,
                mb_symbol's shift) goes to Y0 (even r), or with flag 4 the pair (mb_pair) into the bank's planes.
  OP_PAIRS   3  fpvOS's MCS 10 decoder on the bank in the planes, code rate 1/2, Moonlight's parity signs: a0 = pair p's cell table, a1 = p |
                how many << 8, a2 = where the bits go (320 bytes a pair), a3 = passes left, a4 = where the numbers and head go, or 0.
  OP_REPLY 6, OP_OTHER 9 as fpvOS's

--wide: the program for the 40 MHz mode (written as ml_burst4w.bin). OP_ROW alone, for rows 0..97: with flag 4 the pair's two rows of soft values, a word
a tone (ml_bank.h mb_pack()), 13,824 bytes, go to a4 by DMA; the job does not wait for the DMA's end (the next window's fetch does) unless flag 8 is set.

The planes are fpvOS's MCS 10 layout: block b of model bit b (kind b % 3, Q b / 3) at b / 2 + 3 (b % 2), six rows (the bank's symbol % 6)
of a word per tone, symbol < 6 in the low half. Pair p (0..23) decodes words p and p + 24, both from the same words of the planes.

Checks (fpvOS's simulator, strict timing; WIN from MB_DUMP_WIN, dsp/moonlight/ml_bank_run.c):
  --rows=WIN    the row job's rows against mb_row (float transform: within a unit or two)
  --burst=WIN   whole bursts: the DSP's rows into the C model, its planes bit for bit against the model's, its bank job's bits against
                mb_decode's bytes
SPDX-License-Identifier: AGPL-3.0-or-later
"""
import ctypes
import inspect
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ml_pair_dsp as mp  # noqa: E402

T, ROW, VECS, N, K, Z = 1728, 4 * 1728, 108, 2304, 1152, 96
WIDE = "--wide" in sys.argv             # the 40 MHz mode's program: 98 rows, and with an odd row its pair's soft values packed to shared memory (a4), no decoding
ROWS = 98 if WIDE else 50
HEAD_ROWS = 2 if WIDE else 0            # the header's: no pair job, so no signs kept (the image has no room for them)
SEQ = 2047


def setup(ceva: str):
    global MSched, bb, ca, wk, ldpc, base, kern, dsp_container, D, S
    global fill, fill_const, if_zero, jump, load, pointer, repeat, store
    MSched = mp.setup(ceva)
    bb, ca, wk, ldpc, base = mp.bb, mp.ca, mp.wk, mp.ldpc, mp.base
    import dsp_container as _dc
    import dsp_kernels as _kern
    dsp_container, kern = _dc, _kern
    from words_kernel import fill, fill_const, if_zero, jump, load, pointer, repeat, store  # noqa: F811
    globals().update(fill=fill, fill_const=fill_const, if_zero=if_zero, jump=jump, load=load, pointer=pointer, repeat=repeat, store=store)
    D = bb.D
    S = bb.Shape(4)
    assert S.tones == T and S.row == ROW and S.vecs == VECS
    layout()


def layout():
    """DMEM. fpvOS's cells, turns, transform and decoder tables stay where they are; its DJI tables (0x800..) are not loaded."""
    global PLANES, Y0, WSEQ, CH_TONE, CH_NODE, TAB, MASKS, DESC, CUR, UPC, POWC, OUT_ROW
    PLANES = bb.PLANES
    pl_end = PLANES + 36 * ROW
    Y0 = pl_end                             # the even row, from its job to the odd one's
    WSEQ = Y0 + ROW                         # the white signs, backwards: a row's are a run of them (ml_bank.c mb_pair's m)
    CH_TONE = WSEQ + 4 * 1792               # the pilots' places as addresses: [pattern][parity][row of the pair], 0x200 each
    CH_NODE = CH_TONE + 12 * 0x200          # every 16th tone's pilot before and fraction: [pattern][parity], 0x400 each
    TAB = CH_NODE + 6 * 0x400               # the pair job's channel tables (ml_pair_dsp's TAB): four of 0x800
    x = TAB + 0x2000
    MASKS = PLANES if WIDE else 0x800       # the pilots' signs: [row][parity], 96 words each
    DESC = MASKS + 2 * (ROWS - HEAD_ROWS) * 0x180              # pair p's: where its tables are, where its values go (desc())
    CUR = 0x800 if WIDE else DESC + 24 * 0x80                  # the pair's, while it is at work
    UPC, POWC = CUR + 0x80, CUR + 0x84      # the rows' shift, the first row's power
    bb.COV4 = COV4 = 0xAB00                 # job 1's numbers with four antennas (fpvOS's place, 0x2300, is within the pilots' signs); ap_fpvos.c ML_COV4
    assert POWC + 4 <= COV4 and COV4 + 4 * 29 <= bb.FFT_TABLES
    # ml_pair_dsp's memory: in the symbol's (its window and transform are done with by then), and behind the planes
    m = dict(M0=0x14000, M1=0x15B00, H=0x17600, Y1=bb.TONES, Z=0x20400, G=0x23A00, OUT=0x14000, ROW_OUT=0x1B00,
             TAB=TAB, P_=x, R_=x + 0x200, C_=x + 0x400, NA=x + 0x600, NB=x + 0x800, NODE=x + 0xA00, BR=x + 0x1000, RAMPV=x + 0x3000,
             SC=x + 0x3040, SUMV=x + 0x3080, Y0=Y0)
    for k, v in m.items():
        setattr(mp, k, v)
    mp.WIDE = WIDE
    mp.LEAST = CUR + 0x88                   # 40 MHz: how noisy the quietest pair of this group of 12 was, of the one before; pairs left in it (ml_bank.c mb_believed())
    mp.STEADY = CUR + 0x94                  # the least gain of this burst's pairs so far (mb_steady())
    mp.WAY = CUR + 0x98                     # the job's flag 16: that scale for all, or each pair its own
    assert CUR + 0x9c <= COV4
    assert not WIDE or DESC + 48 * 0x80 <= pl_end
    OUT_ROW = mp.ROW_OUT
    assert mp.H + VECS * 256 <= mp.Y1 and mp.G + 2 * ROW <= bb.ODDS and mp.OUT + 6 * OUT_ROW <= mp.Y1
    assert mp.BR + 64 * mp.NODES <= mp.RAMPV and mp.SUMV + 64 <= bb.NEXT - 64
    assert bb.Pairs.end <= bb.ODDS


# ---- tables
def model(path: str):
    lib = ctypes.CDLL(path)
    lib.mb_init()
    return lib


def pattern_of_sym(sym: int) -> int:
    return (1 + sym // 2) % 3


def carrier(t: int) -> int:
    return t - 864 if t < 864 else t - 863


def data_tones():
    out = []
    for p in range(3):
        out.append([t for t in range(T) if carrier(t) % 9 != (8 + 3 * p) % 9])
        assert len(out[-1]) == 1536
    return out


def white_words() -> bytes:
    w0 = [1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0]
    w = w0[:]
    for i in range(11, SEQ):
        w.append(w[i - 9] ^ w[i - 11])
    # row r's mask of tone t is word t + (t >= 864) + 32 - r % 32
    return struct.pack("<1792I", *(0xFFFFFFFF * w[(2654 - j) % SEQ] for j in range(1792)))


def block(b: int) -> int:
    return b // 2 + 3 * (b % 2)


def channel_tables(lib):
    tone, mask, before, frac = (ctypes.c_uint32 * 96)(), (ctypes.c_uint32 * 96)(), (ctypes.c_uint32 * 112)(), (ctypes.c_uint32 * 112)()
    masks, tones, nodes = bytearray(2 * (ROWS - HEAD_ROWS) * 0x180), bytearray(12 * 0x200), bytearray(6 * 0x400)
    for row in range(ROWS):
        for q in range(2):
            lib.mb_channel_tables(row, q, tone, mask, before, frac)
            if row >= HEAD_ROWS:
                at = (2 * (row - HEAD_ROWS) + q) * 0x180
                masks[at:at + 0x180] = bytes(mask)
            pat = (row // 2) % 3
            for k, y in enumerate((Y0, mp.Y1)):
                at = ((pat * 2 + q) * 2 + k) * 0x200
                tones[at:at + 384] = struct.pack("<96I", *(y + 4 * t for t in tone))
            at = (pat * 2 + q) * 0x400
            nodes[at:at + 448] = struct.pack("<112I", *(mp.C_ + 4 * b for b in before))
            nodes[at + 0x200:at + 0x200 + 448] = bytes(frac)
    return bytes(masks), bytes(tones), bytes(nodes)


def desc() -> bytes:
    out = b""
    for p in range(1, ROWS // 2):
        r0, r1, pat = 2 * p, 2 * p + 1, p % 3
        pa = int(pat != 2)
        sym = (2 * (p - 1)) % 12
        w = [WSEQ + 4 * (32 - r0 % 32), WSEQ + 4 * (32 - r1 % 32)]
        tab = []
        for sg in range(4):
            k, e = sg // 2, sg % 2
            q = e ^ (pa if k == 0 else 1 - pa)
            tab.append((CH_TONE + ((pat * 2 + q) * 2 + k) * 0x200, MASKS + (2 * (r0 + k - HEAD_ROWS) + q) * 0x180, CH_NODE + (pat * 2 + q) * 0x400))
        w += [t[0] for t in tab] + [t[1] for t in tab] + [t[2] for t in tab]
        for s in range(0 if WIDE else 2):
            for kind in range(3):
                for c in range(2):
                    w.append(PLANES + (6 * block(kind + 3 * c) + (sym + s) % 6) * ROW)
        w.append(int(sym >= 6))
        w += [0] * (32 - len(w))
        out += struct.pack("<32I", *w)
    return out


def cells(lib) -> bytes:
    """fpvOS's MCS 10 cell tables (service/ar8030_burst.c ar8030_burst_tables_make(), rate 7) with Moonlight's tones: pair p's at 4608 p"""
    smap = (ctypes.c_uint32 * (48 * N))()
    assert lib.ar8030_interleaver_wide(20, 10, smap) == 48
    turn = (ctypes.c_int * 24)()
    lib.ar8030_ldpc_turns(0, turn)
    dt = data_tones()
    allb = 12 * 1536 * 6
    tab = [0] * (24 * 1152)
    for p in range(24):
        for i in range(N):
            frm = p * N + i // Z * Z + (i % Z + turn[i // Z]) % Z
            at = smap[frm]
            s, j, b = at // (1536 * 6), at // 6 % 1536, at % 6
            assert smap[frm + 24 * N] == (at + allb // 2) % allb
            tone = dt[pattern_of_sym(s)][j]
            assert dt[pattern_of_sym((s + 6) % 12)][j] == tone
            assert b % 2 == (~frm & 1)
            cell = ((b // 2 * 6 + s % 6) * T + tone) | (s // 6) << 15
            assert cell <= 0xFFFF
            tab[p * 1152 + i // 32 * 16 + i % 16] |= cell << (i % 32 // 16 * 16)
    return struct.pack(f"<{len(tab)}I", *tab)


def constants(lib) -> list:
    masks, tones, nodes = channel_tables(lib)
    every = struct.pack("<32I", *([0xFFFFFFFF, 0] * 8 + [0, 0xFFFFFFFF] * 8))
    odds = b"".join(struct.pack("<I", bb.EVERY + 64 * (turn % 2)) for code in bb.CODES for turn in ldpc.frames(ldpc.base_matrices()[code]))
    out = [(MASKS, masks), (DESC, desc()), (WSEQ, white_words()), (CH_TONE, tones), (CH_NODE, nodes),
           (mp.RAMPV, struct.pack("<16I", *(2048 * i for i in range(16)))),
           (bb.EVERY, every), (bb.FFT_TABLES, S.tables.blob), (bb.DECODE, S.code_blob), (bb.ODDS, odds)]
    if WIDE:
        out = [x for x in out if x[0] not in (bb.DECODE, bb.ODDS)]      # (EVERY stays: the turn and the measuring use it too. Without it every row was 0)
    out = [(a, x + bytes(-len(x) % 32)) for a, x in out]
    ends = sorted(out)
    assert all(a + len(x) <= b for (a, x), (b, _) in zip(ends, ends[1:]))
    return out


# ---- code
def const(a, v: int, cell: int) -> None:
    bb.const(a, v, cell)


def flag(a, bit: int, label: str) -> None:
    """to `label` if the row job's flag `bit` is not set"""
    load(a, bb.KEEP, 2)
    a.mov32_d(bit, 3)
    a.nop(5)
    a.band(2, 3)
    a.nop(5)
    if_zero(a, 3, label)


def copy_cell(a, i: int, dst: int, n: int, plus: int = 0) -> None:
    """n vectors from the address in the pair's word i (+ plus bytes) to dst"""
    load(a, CUR + 4 * i, 8)
    a.nop(1)
    if plus:
        a.mov32_d(plus, 9)
        a.nop(5)
        a.add(8, 9, 8)
        a.nop(5)
    a.mov_d_to_r(0, 8)
    a.mov32_r(dst, 2)
    a.nop(5)
    a.call_label(f"copy{n}")
    a.nop(2)


def copy_rows(a, src: int, dst: int, n: int) -> None:
    a.mov32_r(src, 0)
    a.mov32_r(dst, 2)
    a.nop(3)
    a.call_label(f"copy{n}")
    a.nop(2)


def emit_row(a) -> None:
    a.label("op_row")
    load(a, bb.MB_A0, 0)
    load(a, bb.MB_A0 + 4, 2)
    a.mov32_d(0xFF, 3)
    a.nop(5)
    a.shift(2, -8, 4)
    a.nop(5)
    a.band(3, 4)
    a.band(2, 3)
    a.nop(5)
    store(a, 0, bb.IN)
    store(a, 3, bb.SYM)
    store(a, 4, bb.KEEP)
    # four antennas (AT_QUAD), a ring each: as fpvOS's burst program has them, one window a job
    load(a, bb.QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "row_two")
    bb.emit_fetch(a, 4 * S.fft + bb.LATE, bb.IN, wait=False)
    const(a, 1, bb.GOT)
    flag(a, 2, "row_turned4")
    bb.emit_turns4(a, S)
    a.label("row_turned4")
    bb.emit_samples4(a, S)
    jump(a, "row_samples")
    a.label("row_two")
    bb.emit_fetch(a, S.window, bb.IN)
    flag(a, 2, "row_turned")
    bb.emit_turns(a, S)
    a.label("row_turned")
    bb.emit_samples(a, S)
    a.label("row_samples")
    # the transform (bb.emit_bins() without fpvOS's correction of the DJI transmitter)
    a.mov32_r(bb.SAMPLES, 0)
    a.mov32_r(bb.SAMPLES + 4 * S.fft, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(S.fft // 32 * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(3)
    for v, cell in ((bb.SAMPLES + S.fft // 32 * 4, bb.FFT_ARG), (bb.BINS, bb.FFT_OUT), (bb.SCRATCH, bb.FFT_SCR)):
        const(a, v, cell)
    bb.fourstep(a, S.spec, S.tables, bb.FFT_ARG, bb.FFT_OUT, bb.FFT_SCR)
    for src, dst in ((bb.BINS + 4 * (S.fft - T // 2), bb.TONES), (bb.BINS + 4, bb.TONES + 2 * T)):
        copy_rows(a, src, dst, 54)
    a.label("row_made")
    # the burst's first row: its power, the shift (mb_symbol())
    flag(a, 1, "row_scale")
    a.vlbf(0, "vps0")                   # products >> 16
    a.nop(3)
    a.mov32_r(bb.TONES, 0)
    a.mov32_r(mp.Z, 1)
    a.nop(3)
    def square(k):
        x = k.ld(0)
        k.st(k.mul(x, x), 1)
    bb.piped(a, "row_squares", VECS, square, None, 6)
    mp.sum_words(a, mp.Z, VECS, "row_power")
    # below 512: a weak row, whose tones (|y| < 256) give 0 up there. Its squares >> 12 then, which fit (mb_symbol())
    a.shift(3, -9, 4, logical=True)
    a.nop(5)
    if_zero(a, 4, "row_weak")
    jump(a, "row_strong")
    a.label("row_weak")
    a.vlbf(5, "vps0")                   # products >> 12
    a.nop(3)
    a.mov32_r(bb.TONES, 0)
    a.mov32_r(mp.Z, 1)
    a.nop(3)
    bb.piped(a, "row_squares_weak", VECS, square, None, 6)
    mp.sum_words(a, mp.Z, VECS, "row_power_weak")
    a.shift(3, -4, 3, logical=True)
    a.nop(5)
    a.label("row_strong")
    a.mov32_d(0xFFFFFFFE, 6)
    a.nop(5)
    for u in range(-2, 6):
        a.mov32_d(1 << (13 - 2 * u), 7)
        a.nop(5)
        a.sub(3, 7, 8)
        a.nop(5)
        a.shift(8, -31, 8, logical=True)
        a.nop(5)
        a.add(6, 8, 6)
        a.nop(5)
    store(a, 3, POWC)
    store(a, 6, UPC)
    if WIDE:
        const(a, 0, mp.LEAST + 8)       # a new burst, a new group
        const(a, 0, mp.STEADY)
    a.vlbf(1, "vps0")
    a.nop(3)
    a.label("row_scale")
    load(a, UPC, 0)
    a.nop(1)
    a.vmova_a0_vc0()
    a.nop(3)
    a.mov32_r(bb.TONES, 0)
    a.mov32_r(bb.TONES, 2)
    a.nop(3)
    bb.piped(a, "row_shifted", VECS, lambda k: k.st(k.shr(k.ld(0), 0), 2), None, 6)
    a.label("row_shifted_all")
    load(a, bb.SYM, 2)
    a.mov32_d(1, 3)
    a.nop(5)
    a.band(2, 3)
    a.nop(5)
    if_zero(a, 3, "row_even")
    flag(a, 4, "done")
    jump(a, "pair_go")
    a.label("row_even")
    copy_rows(a, bb.TONES, Y0, 108)
    jump(a, "done")

    # ---- the pair: rows 2 p (Y0) and 2 p + 1 (TONES)
    a.label("pair_go")
    load(a, bb.SYM, 2)
    a.nop(1)
    a.shift(2, -1, 2)
    a.nop(5)
    pointer(a, 0, DESC - 0x80, 2, 0x80)
    a.mov32_r(CUR, 2)
    a.mov32_r(64, "s0")
    a.nop(5)
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.nop(3)
    a.vstdw("vi0", 2, mode="s0")
    a.vstdw("vi1", 2, mode="s0")
    a.nop(3)
    for i, m in enumerate((mp.M0, mp.M1)):
        copy_cell(a, i, m, 54)
        copy_cell(a, i, m + 4 * 864, 54, plus=4 * 865)
    for sg in range(4):
        tb = TAB + 0x800 * sg
        copy_cell(a, 2 + sg, tb, 6)
        copy_cell(a, 6 + sg, tb + 0x200, 6)
        copy_cell(a, 10 + sg, tb + 0x400, 16)
    a.label("pair_tables")
    if WIDE:
        load(a, bb.KEEP, 2)
        a.mov32_d(16, 3)
        a.nop(5)
        a.band(2, 3)
        a.nop(5)
        store(a, 3, mp.WAY)
        a.mov32_d(16, 2)
        a.nop(5)
        a.sub(2, 3, 2)
        a.nop(5)
        if_zero(a, 2, "group_not")      # one scale a burst: the groups stay as they are, for the next burst without it
        load(a, mp.LEAST + 8, 2)
        a.nop(1)
        if_zero(a, 2, "group_new")
        jump(a, "group_go")
        a.label("group_new")
        load(a, mp.LEAST, 3)
        a.nop(1)
        store(a, 3, mp.LEAST + 4)
        const(a, 6, mp.LEAST)
        a.mov32_d(12, 2)
        a.nop(5)
        a.label("group_go")
        a.sub_imm(2, 1, 2)
        a.nop(5)
        store(a, 2, mp.LEAST + 8)
        a.label("group_not")
        a.nop(1)
    info = {}
    mp.emit_pair_body(a, MSched, (0, 1, 2, 3), info)
    a.label("pair_spread")
    if WIDE:
        # both rows, one after the other at OUT, to a4
        load(a, bb.MB_A0 + 16, 1)
        a.mov32_d(mp.OUT, 0)
        a.mov32_d(2 * OUT_ROW, 2)
        a.vlbf(1, "vps0")
        a.nop(5)
        a.call_label("dma_send")
        a.nop(2)
        flag(a, 8, "done")
        a.call_label("dma_wait")
        a.nop(2)
        jump(a, "done")
        return
    a.vmovi(16, 1)
    a.vmovi(-16, 2)
    a.nop(3)
    load(a, CUR + 4 * 26, 2)
    a.nop(1)
    if_zero(a, 2, "spread_low")
    for name in ("hi", "lo"):
        if name == "lo":
            a.label("spread_low")
        for i in range(6):
            load(a, CUR + 4 * (14 + 2 * i), 8)
            load(a, CUR + 4 * (15 + 2 * i), 9)
            a.nop(1)
            a.mov_d_to_r(1, 8)
            a.mov_d_to_r(2, 9)
            if name == "hi":
                a.mov_d_to_r(3, 8)
                a.mov_d_to_r(4, 9)
            a.mov32_r(mp.OUT + OUT_ROW * i, 0)
            a.nop(5)
            a.call_label(f"spread_{name}")
            a.nop(2)
        if name == "hi":
            jump(a, "spread_done")
    a.label("spread_done")
    a.vlbf(1, "vps0")
    a.nop(3)
    jump(a, "done")


def emit_send(a) -> None:
    """dsp_kernels' emit_sub_ddma(is_out=True) as "dma_send", without its wait"""
    a.label("dma_send")
    a.mov_d_to_r(9, 1)
    a.mov12_r(0x01C, "r1")
    a.nop(2)
    a.cpm_out("g1", 1)
    a.mov_d_to_r(9, 0)
    a.mov12_r(0x020, "r1")
    a.nop(2)
    a.cpm_out("g1", 1)
    a.mov32_d(0x5C000000, 3)
    a.nop(4)
    a.bor(2, 3)
    a.nop(4)
    a.mov_d_to_r(9, 3)
    a.mov12_r(0x024, "r1")
    a.nop(2)
    a.cpm_out("g1", 1)
    a.nop(12)                           # until the busy bit is up
    a.ret()
    a.nop(2)


def emit_subs_ml(a) -> None:
    for n, most in ((6, 3), (16, 8), (54, 6), (108, 6)):
        a.label(f"copy{n}")
        bb.piped(a, f"copy{n}_end", n, lambda k: k.st(k.ld(0), 2), None, most)
        a.ret()
        a.nop(2)
    if WIDE:
        emit_send(a)
        return

    def lo(k):
        x = k.ld(0)
        k.st(k.shr(k.shr(x, 1, "lshift"), 2, "lshift"), 1)
        k.st(k.shr(x, 2, "lshift"), 2)

    def hi(k):
        x = k.ld(0)
        k.st(k.alu("vxor", k.ld(3), k.shr(x, 1, "lshift")), 1)
        k.st(k.alu("vxor", k.ld(4), k.shr(k.shr(x, 2, "lshift"), 1, "lshift")), 2)
    for name, body in (("lo", lo), ("hi", hi)):
        a.label(f"spread_{name}")
        bb.piped(a, f"spread_{name}_end", VECS, body, None, 6)
        a.ret()
        a.nop(2)


def pairs_ml():
    """bb.emit_pairs() for Moonlight: rate 7's layout with code 1/2, and the parity columns' signs turned instead of the data ones'"""
    src = inspect.getsource(bb.emit_pairs)
    old = '            if name == "data":\n'
    assert src.count(old) == 1
    src = src.replace(old, '            if name == "parity":\n')
    env = dict(vars(bb))
    env["RATES"] = {bb.SIX: (0, 440, D["MOST"], 0)}
    exec(src, env)
    return env["emit_pairs"]


def build(lib, first: bytes):
    boot, boot_words = kern.build_clean_bootstrap(boot_addr=bb.BOOT_BASE, stage_addr=bb.STAGE_BASE, entry_pmem=base.BOOT_BASE)
    data = [(2, at, x) for at, x in constants(lib)]
    a = ca.CevaAsm(bb.PMEM_BASE)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    bb.fetch_constants(a, dsp_container.pack_container(data), bb.STAGE_BASE)
    for cell in (bb.MB_OP, bb.MB_JOBS, bb.SIGNS, bb.HAVE, UPC, bb.QUAD) + ((mp.LEAST, mp.LEAST + 4, mp.LEAST + 8, mp.STEADY) if WIDE else ()):
        const(a, 0, cell)
    const(a, bb.MAGIC, bb.MB_MAGIC)

    a.label("idle")
    a.mov32_r(bb.MB_OP, 4)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.cmp_eq_zero(1, pr=0)
    for op in (1, 2, 3):
        a.cmp_eq_imm4(1, op, pr=op)
    a.nop(2)
    a.br("idle", cc="pr0")
    a.nop(1)
    for op, name in ((1, "op_measure"), (2, "op_row"), (3, "op_pairs")):
        a.br(name, cc=f"pr{op}")
        a.nop(1)
    a.cmp_eq_imm4(1, bb.OP_REPLY, pr=0)
    a.nop(3)
    a.br("op_reply", cc="pr0")
    a.nop(1)
    a.cmp_eq_imm4(1, bb.OP_OTHER, pr=0)
    a.nop(3)
    a.br("op_other", cc="pr0")
    a.nop(1)
    jump(a, "done")

    a.label("op_other")
    bb.fetch_constants(a, first, base.STAGE_BASE)
    a.labels["first"] = base.ENTRY
    jump(a, "first")
    a.label("op_reply")
    base.emit_reply(a, S.tables)
    jump(a, "done")
    a.label("op_measure")
    load(a, bb.QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "measure_two")
    bb.emit_measure4(a)
    jump(a, "done")
    a.label("measure_two")
    bb.emit_measure(a)
    jump(a, "done")
    a.label("op_pairs")
    if not WIDE:
        const(a, bb.SIX, bb.num("RATE"))
        pairs_ml()(a, S)
    jump(a, "done")
    emit_row(a)

    a.label("done")
    load(a, bb.MB_JOBS, 1)
    a.add_imm(1, 1, 1)
    a.nop(5)
    store(a, 1, bb.MB_JOBS)
    a.mov32_d(0, 0)
    a.nop(5)
    store(a, 0, bb.MB_OP)
    jump(a, "idle")

    bb.emit_sub_rows(a, S)
    emit_subs_ml(a)
    bb.emit_subs_measure(a)
    bb.emit_subs_measure4(a)
    bb.emit_subs_fetch(a)
    if not WIDE:
        wk.emit_sub_gather(a, "gather", PLANES)
    kern.emit_sub_ddma(a, is_out=False, label="dma_in")
    kern.emit_sub_ddma(a, is_out=True, label="dma_out")
    base.emit_sub_pick_even(a, "pick", bb.WINDOW, bb.SAMPLES, S.window)
    base.emit_sub_turn(a, "reply_turn", base.REPLY_SYM, base.SYMBOL)
    kern.emit_sub_transpose_vtrans(a)
    kern.emit_sub_bitrev_stage0(a, 1, "sub_stage0_v1")
    for v in (1, 2, 4):
        for div2 in (False, True):
            kern.emit_sub_fft_stage(a, v, div2, f"sub_stage_v{v}_{'div2' if div2 else 'nosc'}")
    kern.emit_sub_bitrev_stage0(a, 4, "sub_stage0_v4")
    kern.emit_sub_twiddle_mul(a)
    kern.emit_sub_stage_tw2d_v2(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div4")
    kern.emit_sub_r4_stage2_v2(a, True, "sub_r4_stage2_v2_quarter")
    for code, matrix in ldpc.base_matrices().items():
        if code in bb.CODES and not WIDE:
            ldpc.emit_check(a, f"{code}_check", matrix, bb.Pairs.place)
    if not WIDE:
        ldpc.emit_pass(a, "pass", bb.Pairs.place)
    assert all(a.labels[label] - at >= 16 for label, at in a.loops), [x for x in a.loops if a.labels[x[0]] - x[1] < 16]
    code, words = a.finalize(align_bytes=32)
    assert bb.PMEM_BASE + len(code) <= 0x40000, hex(len(code))
    parts = [(1, bb.PMEM_BASE + o, code[o:o + 4096]) for o in range(0, len(code), 4096)]
    image = dsp_container.pack_container(data + parts)
    room = bb.K["dsp_burst_cells_base"] - bb.K["dsp_burst_base"]
    print(f"image: code {len(code)} bytes, constants {sum(len(x) for _, _, x in data)} bytes, all {len(image)} of {room}")
    print(f"room left {room - len(image)}")
    assert len(image) <= room
    return boot, image, a, words, boot_words


# ---- the simulator
class Dsp:
    def __init__(self, a, words, image: bytes) -> None:
        self.a = a
        self.sim = bb.Aligned(words, base_addr=bb.PMEM_BASE, strict_timing=True)
        self.sim.load_bytes(bb.STAGE_BASE, image)
        self.idle = a.labels["idle"]
        self.sim.run(start_addr=bb.PMEM_BASE, stop_at={self.idle}, max_packets=500_000)
        assert self.sim.read_u32(bb.MB_MAGIC) == bb.MAGIC

    def job(self, op: int, *args: int, stops=()) -> int:
        sim = self.sim
        for i, v in enumerate(args):
            sim.write_u32(bb.MB_A0 + 4 * i, v & 0xFFFFFFFF)
        sim.write_u32(bb.MB_OP, op)
        p0, jobs = sim.pkt, sim.read_u32(bb.MB_JOBS)
        here = bb.PMEM_BASE + 2 * sim._exec_packet((self.idle - bb.PMEM_BASE) // 2, self.idle)
        sim.pkt += 1
        for stop, then in stops:
            sim.run(start_addr=here, stop_at={self.a.labels[stop]}, max_packets=sim.pkt + 2_000_000)
            then()
            here = self.a.labels[stop]
        sim.run(start_addr=here, stop_at={self.idle}, max_packets=sim.pkt + 4_000_000)
        assert not sim.move and sim.read_u32(bb.MB_OP) == 0 and sim.read_u32(bb.MB_JOBS) == jobs + 1
        return sim.pkt - p0

    def words(self, at: int, n: int) -> list:
        return list(struct.unpack(f"<{n}I", self.sim.dump_bytes(at, 4 * n)))


REC = 4 * (4 + 132 + 2 + 2 * 2048 + T)


def records(path: str):
    data = open(path, "rb").read()
    for i in range(len(data) // REC):
        b = data[i * REC:(i + 1) * REC]
        r, burst, ants, first = struct.unpack_from("<4i", b)
        turns = b[16:16 + 4 * 132]
        dc = b[16 + 4 * 132:16 + 4 * 134]
        win = b[16 + 4 * 134:16 + 4 * 134 + 4 * 4096]
        row = struct.unpack_from(f"<{2 * T}h", b, 16 + 4 * 134 + 4 * 4096)
        yield dict(r=r, burst=burst, ants=ants, first=first, turns=turns, dc=dc, win=win, row=row)


RING_SIZE = 0x20000


def row_job(dsp: Dsp, rec, flags: int, n: int, got: dict) -> int:
    """The row's window in the ring (across its end every third row), its job; the row as made to got["row"]"""
    sim, ring = dsp.sim, bb.K["iq_ring_base"]
    at = RING_SIZE - 4096 if n % 3 == 1 else 0x1000
    w = rec["win"]
    part = min(len(w), RING_SIZE - at)
    sim.load_bytes(ring + at, w[:part])
    if part < len(w):
        sim.load_bytes(ring, w[part:])
    if not os.environ.get("MLD_TURNS_ONCE") or flags & 1:   # the bridge writes the turns once a burst (its first row)
        sim.load_bytes(bb.TURNS, rec["turns"])
    wscale = float(os.environ.get("MLD_WSCALE", "0"))    # the bridge's antenna weights in the coarse turns (fpvOS's comb: |w| ~ 0.17..0.3)
    if wscale and (not os.environ.get("MLD_TURNS_ONCE") or flags & 1):
        tw = bytearray(rec["turns"])
        for k in range(64, 128):
            re, im = struct.unpack_from("<hh", tw, 4 * k); struct.pack_into("<hh", tw, 4 * k, int(round(re * wscale)), int(round(im * wscale)))
        rec = dict(rec); rec["turns"] = bytes(tw); sim.load_bytes(bb.TURNS, rec["turns"])
    if os.environ.get("MLD_LEAD") and (not os.environ.get("MLD_TURNS_ONCE") or flags & 1):   # the bridge's lead words (fpvos_burst_turns_n)
        import math
        tw = bytearray(rec["turns"]); fine1 = struct.unpack_from("<hh", tw, 4)
        step = round(math.atan2(fine1[1], fine1[0]) / (2 * math.pi) * 2**32)       # the model's carrier, turns a sample (signed)
        for k in range(3):
            ang = ((step * k * 2304 + (401099233 if k else 0)) % 2**32) / 2**32 * 2 * math.pi
            struct.pack_into("<hh", tw, 4 * (128 + k), int(round(16384 * math.cos(ang))), int(round(16384 * math.sin(ang))))
        rec = dict(rec); rec["turns"] = bytes(tw); sim.load_bytes(bb.TURNS, rec["turns"])
    add = int(os.environ.get("MLD_TIMES_ADD", "0"))     # the bridge's larger shift (fpvos_burst_times() never goes below 3)
    if add:
        tw = bytearray(rec["turns"]); t = struct.unpack_from("<I", tw, 4 * 131)[0] + add; struct.pack_into("<I", tw, 4 * 131, t)
        if not os.environ.get("MLD_TURNS_ONCE") or flags & 1:
            sim.load_bytes(bb.TURNS, bytes(tw))
        dc = struct.unpack("<4h", rec["dc"]); sim.load_bytes(bb.DC, struct.pack("<4h", *[max(-32768, min(32767, v << add)) for v in dc]))
    else:
        sim.load_bytes(bb.DC, rec["dc"])

    def take():
        got["row"] = struct.unpack(f"<{2 * T}h", sim.dump_bytes(bb.TONES, 4 * T))
    return dsp.job(2, ring + at, rec["r"] | flags << 8, ring + RING_SIZE, RING_SIZE, stops=(("row_made", take),))


def check_rows(dsp: Dsp, path: str, most: int) -> int:
    """The DSP's fixed point transform truncates: its rows are a little lower (about half a unit), most just above DC (tones 864 on, up to
    about 13 units for the first few), the same in every row. So: off by at most 4 away from there, 16 there."""
    worst, n, hist, last_burst, near = 0, 0, {}, -1, 0
    for rec in records(path):
        if n >= most:
            break
        flags = 2 | (rec["burst"] != last_burst)
        last_burst = rec["burst"]
        if os.environ.get("MLD_HW"):                 # a readback: the hardware's shift (its UPC word in "first"), no new shift from this row
            flags = 2
            dsp.sim.write_u32(UPC, rec["first"] & 0xFFFFFFFF)
        got = {}
        pk = row_job(dsp, rec, flags, n, got)
        if os.environ.get("MLD_HW") and os.environ.get("MLD_HW_SCALE"):   # compare with the simulator's row scaled by the hardware's shift
            u = struct.unpack("<i", struct.pack("<I", rec["first"] & 0xFFFFFFFF))[0]
            got["row"] = [max(-32768, min(32767, v << u if u >= 0 else v >> -u)) for v in got["row"]]
        if os.environ.get("MLD_DUMP_ROWS"):          # the simulator's row next to the record's (hardware's) one
            with open(os.environ["MLD_DUMP_ROWS"], "ab") as f:
                f.write(struct.pack(f"<{2 * T}h", *got["row"]) + struct.pack(f"<{2 * T}h", *rec["row"]))
        off = [x - y for x, y in zip(got["row"], rec["row"])]
        d = max(abs(e) for i, e in enumerate(off) if not 864 <= i // 2 < 896)
        near = max(near, max(abs(e) for e in off[2 * 864:2 * 896]))
        big = max(abs(y) for y in rec["row"])
        hist[d] = hist.get(d, 0) + 1
        worst = max(worst, d)
        if n < 3 or d > 4:
            print(f"row {rec['r']} of burst {rec['burst']}: largest {big}, most off by {d}, {pk} packets = {pk / 832:.1f} us")
        n += 1
    print(f"{n} rows: away from tones 864..895 off by at most (largest: rows) {dict(sorted(hist.items()))}; there at most {near}")
    return 0 if worst <= 4 and near <= 16 else 1


def unpack_pair(raw: bytes):
    """emit_pack()'s 320 bytes to the two words' 1152 data bits (service/ar8030_burst.c ar8030_burst_decode()'s order)"""
    lanes = struct.unpack("<160H", raw)
    where = {}
    for v in range(2):
        for i in range(K):
            where.setdefault((i // 16 % 5, 2 * (i % 16) + v), []).append((v, i))
    bits = [[0] * K for _ in range(2)]
    for (q, lane), lst in where.items():
        x = lanes[q * 32 + lane]
        for m, (v, i) in enumerate(lst):
            bits[v][i] = x >> (16 - len(lst) + m) & 1
    return bits


def scrambler():
    s = [1] * 15
    for i in range(15, 32767):
        s.append(s[i - 14] ^ s[i - 15])
    return s


def check_pair_hw(dsp: Dsp, path: str) -> int:
    """Pair readbacks (ml-link --view-readback --view-readback-pair, antenna 0 alone): the same row jobs here (row r0, then r0 + 1 with its
    pair) on the hardware's windows and tables; the pair's output (OUT, 5 rows of 0x1B00) against the hardware's"""
    sim = dsp.sim
    step = 64 + 2 * 8192 + 5 * 0x1B00 + 640 + 128
    data = open(path, "rb").read()
    for i in range(len(data) // step):
        b = data[i * step:(i + 1) * step]
        h = struct.unpack_from("<16I", b)
        if h[0] != 0x4D4C5250:
            continue
        body = b[64:]
        tables = body[2 * 8192 + 5 * 0x1B00:2 * 8192 + 5 * 0x1B00 + 640]
        turns, dc = tables[0x40:0x40 + 4 * 132], tables[0x250:0x250 + 8]
        upc = struct.unpack_from("<I", body, 2 * 8192 + 5 * 0x1B00 + 640)[0]
        hw_out = body[2 * 8192:2 * 8192 + 5 * 0x1B00]
        for k in range(2):
            ant0 = body[k * 8192:(k + 1) * 8192]
            win = b"".join(ant0[4 * n:4 * n + 4] + b"\0\0\0\0" for n in range(2048))   # antenna 1 left out (weight 0)
            rec = dict(r=h[1] + k, burst=i, ants=2, first=upc, turns=turns, dc=dc, win=win, row=(0,) * (2 * T))
            sim.write_u32(UPC, upc)
            row_job(dsp, rec, 2 | (4 if k else 0), 2 * i + k, {})
        sim_out = sim.dump_bytes(mp.OUT, 5 * 0x1B00)
        res = []
        for rr in range(5):
            x = struct.unpack_from("<3456h", hw_out, rr * 0x1B00); y = struct.unpack_from("<3456h", sim_out, rr * 0x1B00)
            same = sum(1 for u, v in zip(x, y) if u == v); diff = max(abs(u - v) for u, v in zip(x, y))
            res.append(f"row {rr}: {same}/3456 equal, most off {diff}")
        print(f"pair readback {i} (rows {h[1]}/{h[1] + 1}, shift {upc}): " + "; ".join(res))
    return 0


def check_bank_hw(dsp: Dsp, path: str, cells_blob: bytes) -> int:
    """Bank captures with the DSP's inputs (ml-link --view-bank-capture, build mlv25 on; antenna 0 alone): the bank's 12 rows here on the
    captured samples (8-bit x 16) at the hardware's window places, with its turn table / DC / scale and shift, the bridge's flags, then
    the bank job; its failing words against the hardware's. Env MLD_BANK_* swaps inputs (see below)."""
    sim = dsp.sim
    cells_at, out_at, head_at = bb.K["dsp_burst_cells_base"], bb.K["dsp_burst_out_base"], bb.K["dsp_burst_out_base"] + 0x4000
    sim.load_bytes(cells_at, cells_blob)
    step = 64 + 64 + 55424 + 896
    data = open(path, "rb").read()
    for i in range(len(data) // step):
        b = data[i * step:(i + 1) * step]
        h = struct.unpack_from("<16I", b)
        if h[0] != 0x4D4C424B:
            continue
        k, hw_fail = h[2], h[5]
        iq = struct.unpack_from("<55424b", b, 128)
        ext = b[128 + 55424:]
        turns, dc = ext[0x40:0x40 + 4 * 132], ext[0x250:0x250 + 8]
        upc = struct.unpack_from("<I", ext, 640)[0]
        at = struct.unpack_from("<13I", ext, 768)
        x0 = at[12]
        if os.environ.get("MLD_BANK_TIMES"):           # a different scale (and the DC with it)
            t0 = struct.unpack_from("<I", turns, 4 * 131)[0]; t1 = int(os.environ["MLD_BANK_TIMES"])
            tw = bytearray(turns); struct.pack_into("<I", tw, 4 * 131, t1); turns = bytes(tw)
            d4 = struct.unpack("<4h", dc); dc = struct.pack("<4h", *[int(v * 2 ** (t1 - t0)) for v in d4])
        if os.environ.get("MLD_BANK_NODC"):
            dc = bytes(8)
        offs = []
        for r in range(12):
            o = (at[r] - x0) & 0xFFFFFFFF
            offs.append(o)
            win = b"".join(struct.pack("<hh", 16 * iq[2 * (o + n)], 16 * iq[2 * (o + n) + 1]) + b"\0\0\0\0" for n in range(2048))
            rec = dict(r=2 + 12 * k + r, burst=i, ants=2, first=upc, turns=turns, dc=dc, win=win, row=(0,) * (2 * T))
            sim.write_u32(UPC, upc)
            pair = 4 if r % 2 == 1 else 0
            row_job(dsp, rec, 2 | pair, 12 * i + r, {})
        dsp.job(3, cells_at, 0 | 24 << 8, out_at, 144, head_at)
        head = dsp.words(head_at + 4 * bb.D["NUM_WORDS"], bb.D["HEAD_WORDS"])
        fails = head[16:16 + 24]
        bad = sum((f & 0xFFF) != 0 for f in fails) + sum((f >> 16) != 0 for f in fails)
        print(f"capture {i} bank {k} (shift {upc}, times {struct.unpack_from('<I', turns, 4 * 131)[0]}, window offsets {offs[0]}..{offs[-1]}): simulator {bad}/48 failing, hardware {hw_fail}/48")
    return 0


def check_burst(dsp: Dsp, lib, path: str, cells_blob: bytes, banks_out: str = "") -> int:
    """banks_out: each bank looked at as the bridge passes it on (its bits, then the head), the model's bytes, its failing words (int32)"""
    bo = open(banks_out, "wb") if banks_out else None
    sim = dsp.sim
    st = ctypes.create_string_buffer(2 << 20)
    soft_at = 12 + 4 * T * 2 + 4         # mb_state: up, zshift, row_first, held, last_raw, power, then soft
    cells_at, out_at, head_at = bb.K["dsp_burst_cells_base"], bb.K["dsp_burst_out_base"], bb.K["dsp_burst_out_base"] + 0x4000
    sim.load_bytes(cells_at, cells_blob)
    sdata = scrambler()
    bad_all, banks_seen, last_burst, n, even_done, skipped, decoded = 0, 0, -1, 0, False, 0, 0
    row_pk, pair_pk, bank_pk = [], [], []
    for rec in records(path):
        r = rec["r"]
        new = rec["burst"] != last_burst
        if new:
            lib.mb_begin(st)
            last_burst, even_done, pairs_in = rec["burst"], False, {}
        pair = r % 2 == 1 and even_done and 3 <= r <= 49
        if pair:
            pairs_in.setdefault((r // 2 - 1) // 6, set()).add(r // 2)
        got = {}
        pk = row_job(dsp, rec, (2 if (new or not os.environ.get("MLD_TURNS_ONCE")) else 0) | int(new) | 4 * pair, n, got)
        (pair_pk if pair else row_pk).append(pk)
        n += 1
        even_done = r % 2 == 0
        row = (ctypes.c_int16 * (2 * T))(*got["row"])
        bank = lib.mb_symbol(st, r, row)
        up_m, up_d = struct.unpack_from("<i", st.raw, 0)[0], struct.unpack("<i", struct.pack("<I", sim.read_u32(UPC)))[0]
        if new and up_m != up_d:
            print(f"burst {rec['burst']}: the rows' shift {up_d}, the model's {up_m}")
            bad_all += 1
        if bank < 0:
            continue
        if len(pairs_in.get(bank, ())) < 6:
            print(f"burst {rec['burst']} bank {bank}: {len(pairs_in.get(bank, ()))} of its 6 pairs in the snapshot, not looked at")
            skipped += 1
            continue
        banks_seen += 1
        # the planes against the model's
        soft = struct.unpack_from(f"<{3 * 12 * T * 2}h", st.raw, soft_at + bank * 3 * 12 * T * 4)
        dsp_pl = sim.dump_bytes(PLANES, 36 * ROW)
        diff = 0
        for s in range(12):
            for kind in range(3):
                for c in range(2):
                    blk = block(kind + 3 * c)
                    rowb = dsp_pl[(6 * blk + s % 6) * ROW:(6 * blk + s % 6 + 1) * ROW]
                    vals = struct.unpack(f"<{2 * T}h", rowb)[s // 6::2]
                    want = soft[((kind * 12 + s) * T) * 2 + c::2][:T]
                    diff += sum(x != y for x, y in zip(vals, want))
        # the bank job, in three parts as the bridge may do it
        pk = 0
        chunk = int(os.environ.get("MLD_CHUNK", "8")); budget = int(os.environ.get("MLD_BUDGET", str(24 * 12)))
        for p0 in range(0, 24, chunk):
            pk += dsp.job(3, cells_at + 4608 * p0, p0 | chunk << 8, out_at + 320 * p0, budget, head_at if p0 + chunk >= 24 else 0)
        bank_pk.append(pk)
        if os.environ.get("MLD_DUMP_DMEM") and not os.path.exists(os.environ["MLD_DUMP_DMEM"]):   # the same ranges as ml-link --view-dmem, after a bank job
            with open(os.environ["MLD_DUMP_DMEM"], "wb") as f:
                for a0, n0 in ((0x0800, 0xd000), (0xd800, 0x2800), (0x2b600, 0x180), (0x6a700, 0x4c00), (0x74300, 0x80)):
                    f.write(struct.pack("<16I", 0x4D4C444D, a0, n0, 0, *([0] * 12)) + sim.dump_bytes(a0, n0))
        bits = [unpack_pair(sim.dump_bytes(out_at + 320 * p, 320)) for p in range(24)]
        head = dsp.words(head_at + 4 * bb.D["NUM_WORDS"], bb.D["HEAD_WORDS"])
        fails = [head[bb.D["H_FAILS"] + p] for p in range(24)]
        mbytes = (ctypes.c_uint8 * (48 * 144))()
        used = ctypes.c_int()
        mbad = lib.mb_decode(st, bank, 16, mbytes, ctypes.byref(used))
        same, dbad, dok = 0, 0, 0
        for w in range(48):
            p, v = w % 24, w // 24
            b = bytearray(144)
            for i in range(K):
                at = w * K + i
                if bits[p][v][i] ^ sdata[(5097 + at) % 32767]:
                    b[at // 8 - w * 144] |= 0x80 >> at % 8
            f = fails[p] >> (16 * v) & (0xFFFF if v else 0xFFF)
            dbad += f != 0
            if not f:
                dok += 1
                same += bytes(b) == bytes(mbytes[w * 144:(w + 1) * 144])
        if bo:
            bo.write(sim.dump_bytes(out_at, 24 * 320) + sim.dump_bytes(head_at, 640) + bytes(mbytes) + struct.pack("<i", mbad))
        ok = diff == 0 and dbad == mbad and same == dok
        decoded += dok
        bad_all += not ok
        took = [f >> 12 & 15 for f in fails]
        print(f"burst {rec['burst']} bank {bank}: planes {'bit for bit' if not diff else f'DIFFER in {diff} values'}; words corrected the same as "
              f"the model's {same} of {dok}; failing words DSP {dbad}, model {mbad}; passes a pair {min(took)}..{max(took)}; bank job {pk} packets = {pk / 832:.0f} us")
    if row_pk:
        print(f"row jobs {min(row_pk)}..{max(row_pk)} packets = {max(row_pk) / 832:.1f} us; with the pair {min(pair_pk or [0])}..{max(pair_pk or [0])} "
              f"= {max(pair_pk or [0]) / 832:.1f} us")
    print(f"banks {banks_seen} (and {skipped} with rows missing), not the same as the model {bad_all}; words corrected {decoded} of {48 * banks_seen}")
    return 1 if bad_all or not banks_seen else 0


def check_wide(dsp: Dsp, lib, path: str) -> int:
    """--wide: whole bursts at 40 MHz: the DSP's rows into the C model, its packed pairs in shared memory word for word against the model's"""
    sim = dsp.sim
    st = ctypes.create_string_buffer(8 << 20)
    lib.mb_packed.restype = ctypes.POINTER(ctypes.c_uint32)
    to0 = bb.K["dsp_burst_out_base"]
    last_burst, n, even_done, pairs, wrong, guard = -1, 0, False, 0, 0, 0
    turns = int(os.environ.get("MLD_STEADY", "0"))       # 0: each pair its own scale; 1: one a burst; 2: by turns
    way = ctypes.c_int.in_dll(lib, "mb_way")
    row_pk, pair_pk = [], []
    for rec in records(path):
        r = rec["r"]
        new = rec["burst"] != last_burst
        if new:
            lib.mb_begin(st)
            last_burst, even_done = rec["burst"], False
            way.value = int(turns == 1 or turns == 2 and rec["burst"] % 2 == 1)
        pair = r % 2 == 1 and even_done and 3 <= r < ROWS
        got = {}
        to = to0 + 16 * (n % 5)
        sim.load_bytes(to0, b"\xee" * (4 * ROW))
        sim.write_u32(bb.MB_A0 + 16, to)
        pk = row_job(dsp, rec, 2 | int(new) | 12 * pair | 16 * way.value, n, got)
        (pair_pk if pair else row_pk).append(pk)
        n += 1
        even_done = r % 2 == 0
        # the rows themselves against the model's own (mb_row): what follows compares the pair job only, with the model fed the DSP's rows, and 0 is the same as 0
        off = max(abs(x - y) for i, (x, y) in enumerate(zip(got["row"], rec["row"])) if not 864 <= i // 2 < 896)
        if off > max(6, max(map(abs, rec["row"])) // 60):
            print(f"row {r} of burst {rec['burst']}: off by {off}, largest {max(map(abs, rec['row']))}")
            wrong += 1
        row = (ctypes.c_int16 * (2 * T))(*got["row"])
        lib.mb_symbol(st, r, row)
        up_m, up_d = struct.unpack_from("<i", st.raw, 0)[0], struct.unpack("<i", struct.pack("<I", sim.read_u32(UPC)))[0]
        if new and up_m != up_d:
            print(f"burst {rec['burst']}: the rows' shift {up_d}, the model's {up_m}")
            wrong += 1
        out = sim.dump_bytes(to0, 4 * ROW)
        off = to - to0
        if not pair:
            guard += out != b"\xee" * (4 * ROW)
            continue
        want = b"".join(ctypes.string_at(lib.mb_packed(st, r - 1 + s), ROW) for s in range(2))
        pairs += 1
        have = out[off:off + 2 * ROW]
        if have != want:
            wrong += 1
            print(f"rows {r - 1}, {r} of burst {rec['burst']}: {sum(have[4 * i:4 * i + 4] != want[4 * i:4 * i + 4] for i in range(2 * T))} of {2 * T} words differ")
        guard += out[:off] != b"\xee" * off or out[off + 2 * ROW:] != b"\xee" * (2 * ROW - off)
    print(f"row jobs {min(row_pk)}..{max(row_pk)} packets = {max(row_pk) / 832:.1f} us; with the pair {min(pair_pk or [0])}..{max(pair_pk or [0])} = {max(pair_pk or [0]) / 832:.1f} us")
    print(f"{n} rows, {pairs} pairs: {pairs - wrong} word for word as the model's, {wrong} not; {guard} jobs wrote outside their place")
    return 1 if wrong or guard or not pairs else 0


def main() -> int:
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = dict(x[2:].split("=", 1) if "=" in x else (x[2:], "1") for x in sys.argv[1:] if x.startswith("--"))
    setup(args[0])
    lib = model(opt.get("model", os.path.join(HERE, "build", "ml_model40.so" if WIDE else "ml_model.so")))
    first = base.build()[1]
    boot, image, a, words, boot_words = build(lib, first)
    blob = b"" if WIDE else cells(lib)
    if "out" in opt:
        os.makedirs(opt["out"], exist_ok=True)
        for name, x in (("ml_burst4w.bin", image),) if WIDE else (("ml_burst4.bin", image), ("ml_burst_boot.bin", boot), ("ml_cells.bin", blob)):
            with open(os.path.join(opt["out"], name), "wb") as f:
                f.write(x)
        print(f"written to {opt['out']}")
    rc = 0
    if "rows" in opt:
        rc |= check_rows(Dsp(a, words, image), opt["rows"], int(opt.get("rows-n", 12)))
    if "burst" in opt and WIDE:
        rc |= check_wide(Dsp(a, words, image), lib, opt["burst"])
    elif "burst" in opt:
        rc |= check_burst(Dsp(a, words, image), lib, opt["burst"], blob, opt.get("banks-out", ""))
    if "bank-hw" in opt:
        rc |= check_bank_hw(Dsp(a, words, image), opt["bank-hw"], blob)
    if "pair-hw" in opt:
        rc |= check_pair_hw(Dsp(a, words, image), opt["pair-hw"])
    return rc


if __name__ == "__main__":
    sys.exit(main())
