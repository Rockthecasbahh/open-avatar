"""ml_pair_dsp.py FPVOS_CEVA_DIR DUMP [--pairs=N] [--from=K]
   ml_pair_dsp.py FPVOS_CEVA_DIR ROWS --rows

The Moonlight pair job (dsp/moonlight/ml_bank.c mb_pair: Alamouti sums, gains, scale, soft values) as a CEVA-XC program, made with fpvOS's assembler
and scheduler and run on fpvOS's simulator (strict timing). Each record of DUMP (written by the C model with MB_DUMP=FILE) gives a pair's
inputs; the program's results must equal the model's bit for bit.

FPVOS_CEVA_DIR: the fpvOS tree's dsp/ceva (build_fpvos_burst.py, ldpc_kernel.py, sdk/). Nothing of it is changed: the scheduler is
extended here (lane min and max, which take vi0..vi7 only).

Memory (DMEM bytes): the rows, white-sign masks and channels in; Z, G between the passes; six output rows (stream s, plane k).
SPDX-License-Identifier: AGPL-3.0-or-later
"""
import inspect
import os
import struct
import sys
import textwrap

TONES, VECS = 1728, 108
Y0, Y1, M0, M1, H = 0x10000, 0x12000, 0x14000, 0x16000, 0x18000
Z, G, OUT, SUMV, SC = 0x20000, 0x24000, 0x28000, 0x34000, 0x34100
ROW = TONES * 4
TAB = 0x38000                       # channel job j (row 2 p + j // 2, parity j % 2): tone addresses, masks, node addresses, fractions
P_, R_, C_, NA, NB, NODE, BR, RAMPV = 0x3C000, 0x3C200, 0x3C400, 0x3C600, 0x3C800, 0x3CA00, 0x3D000, 0x3F000
NODES = TONES // 16 + 1
NOISY = int(os.environ.get("ML_NOISY", "7"))    # ml_bank.h MB_NOISY
WIDE = False                        # the 40 MHz program (dsp/moonlight/ml_dsp_build.py --wide): a tone's soft values in one word (ml_bank.c mb_pack()), a row of them per stream
NUM, FLOOR = 307202375, 9376        # kq = NUM / max(gains summed >> 4, FLOOR), as ml_bank.c's scale_of()


def setup(ceva: str):
    sys.path[:0] = [ceva, ceva + "/sdk"]
    global ca, ldpc, bb, base, wk, ceva_sim
    import ceva_asm as ca
    import ceva_sim
    import ldpc_kernel as ldpc
    import words_kernel as wk
    import build_fpvos_dsp as base
    import build_fpvos_burst as bb

    # lane min and max through the scheduler's ALU path
    plain = ca.enc_vb_alu

    def enc(op, va, vb, vd, parallel=False):
        return ca.enc_vb_minmax(op, va, vb, vd, parallel) if op in ca.VB_MINMAX else plain(op, va, vb, vd, parallel)
    ca.enc_vb_alu = enc

    # a scheduler whose values that go into a min or max are in vi0..vi7
    src = textwrap.dedent(inspect.getsource(ldpc.Sched.run))
    old = 'or not r.startswith("vo"))]'
    assert src.count(old) == 1
    src = src.replace(old, old[:-1] + ' and (not any(ops[u][0] in ("vmin16", "vmax16") for u in users[i]) or ca.resolve_vreg(r) < 8)]')
    for old in ('enc_vlddw(args[0], reg[i], mode="s0"', 'enc_vstdw(reg[args[0]], args[1], mode="s0"'):
        assert src.count(old) == 1
        ptr = "args[0]" if "vlddw" in old else "args[1]"
        src = src.replace(old, old.replace('mode="s0"', f'mode=self.modes.get({ptr}, "s0")'))
    env = dict(vars(ldpc))
    exec(src, env)

    class MSched(ldpc.Sched):
        LAT = dict(ldpc.Sched.LAT, vmin16=2, vmax16=2)
        modes: dict = {}
        run = env["run"]
    return MSched


def piped(a, MSched, label: str, n: int, body, regs, most: int) -> int:
    """bb.piped() with MSched; returns the packets of a pass"""
    per = max(d for d in range(1, most + 1) if n % d == 0)
    k = MSched(regs)
    k.end = label
    for _ in range(per):
        body(k)
    a.mov32_r(64, "s0")
    wk.repeat(a, n // per, label)
    at = a.pc
    bb.scheduled(a, k, 2)
    return (a.pc - at) // 2, per


def gather(a, label: str, n: int, table: int, outs: tuple, second: bool = False) -> None:
    """n words by an address table, four at a time: (r0) addresses; to (r1), and with `second` the word after each to (r2)"""
    a.mov32_r(table, 0)
    a.mov32_r(outs[0], 1)
    if second:
        a.mov32_r(outs[1], 2)
    a.nop(3)
    wk.repeat(a, n // 4, label)
    for i in range(4):
        a.ldw(0, 8 + i, post_inc=True)
    a.nop(5)
    for i in range(4):
        a.mov_d_to_r(4 + i, 8 + i)
    a.nop(5)
    for i in range(4):
        a.ldw(4 + i, 12 + i, post_inc=second)
    if second:
        for i in range(4):
            a.ldw(4 + i, 8 + i)
    a.nop(5)
    for i in range(4):
        a.stw(12 + i, 1, post_inc=True)
    for i in range(4):
        if second:
            if i == 3:
                a.label(label)
            a.stw(8 + i, 2, post_inc=True)
    if not second:
        a.nop(1)
        a.label(label)
        a.nop(1)
    a.nop(2)


SMOOTH = os.environ.get("ML_SMOOTH", "111")   # how a pilot and its two neighbours are weighed in the channel: 111 as ml_bank.c mb_channel(), 121, 161


def channel(a, MSched, j: int, y: int, h_at: int) -> None:
    """mb_channel() of one parity: its pilots by their table, signs off, the mean of three, every 16th tone, and the line between; to h_at
    on, a vector every 256 bytes (the pair job's interleaved channels)"""
    tb = TAB + 0x800 * j
    a.vlbf(1, "vps0")                   # products >> 15
    a.nop(3)
    gather(a, f"pilots{j}", 96, tb, (P_,))
    # raw = (P xor mask) - mask, then the ends doubled
    for r, at in enumerate((P_, tb + 0x200, R_)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(3)
    k = MSched(wk.REGS)
    for _ in range(6):
        m = k.ld(1)
        k.st(k.alu("vsub16", k.alu("vxor", k.ld(0), m), m), 2)
    bb.scheduled(a, k, 2)
    for r, at in ((3, R_), (4, R_ + 380), (5, R_ - 4), (6, R_ + 384)):
        a.mov32_r(at, r)
    a.nop(3)
    a.ldw(3, 8)
    a.ldw(4, 9)
    a.nop(5)
    a.stw(8, 5)
    a.stw(9, 6)
    # c = the three summed, x 10923 / 2^15
    for r, at in enumerate((R_ - 4, R_, R_ + 4, C_)):
        a.mov32_r(at, r)
    wk.fill_const(a, {"111": 10923, "121": 8192, "161": 4096}[SMOOTH], "vi11")
    a.mov32_r(64, "s0")
    a.nop(3)
    k = MSched(wk.free("vi11"))
    for _ in range(6):
        p, q, r = k.ld(0), k.ld(1), k.ld(2)
        if SMOOTH == "121":                 # the pilot itself twice: a row a few samples off its place loses less
            k.st(k.mul(k.alu("vadd16", k.alu("vadd16", p, q), k.alu("vadd16", q, r)), "vi11"), 3)
        elif SMOOTH == "161":
            t = k.alu("vadd16", q, q)
            k.st(k.mul(k.alu("vadd16", k.alu("vadd16", p, r), k.alu("vadd16", t, k.alu("vadd16", t, t))), "vi11"), 3)
        else:
            k.st(k.mul(k.alu("vadd16", k.alu("vadd16", p, q), r), "vi11"), 3)
    bb.scheduled(a, k, 2)
    # the pilots' distance from that, 8 times, squared >> 15: the row's noise (ml_bank.c mb_channel()'s s_noise), added up in emit_pair_body()
    for r, at in enumerate((R_, C_, Z + 384 * j)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(3)
    k = MSched(wk.REGS)
    for _ in range(6):
        d = k.alu("vsub16", k.ld(0), k.ld(1))
        for _ in range(3):
            d = k.alu("vadd16", d, d)
        k.st(k.mul(d, d), 2)
    bb.scheduled(a, k, 2)
    # every 16th tone: c[i] + (c[i + 1] - c[i]) f
    gather(a, f"nodes{j}", 112, tb + 0x400, (NA, NB), second=True)
    for r, at in enumerate((NA, NB, tb + 0x600, NODE)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(3)
    k = MSched(wk.REGS)
    for _ in range(7):
        x = k.ld(0)
        k.st(k.alu("vadd16", x, k.mul(k.alu("vsub16", k.ld(1), x), k.ld(2))), 3)
    bb.scheduled(a, k, 2)
    # each node in every place of a vector
    a.mov32_r(NODE, 0)
    a.mov32_r(BR, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    wk.repeat(a, NODES, f"broad{j}")
    a.ldw(0, 1, post_inc=True)
    a.nop(5)
    a.mov_a_to_a(0, 1)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.vfill(0, "vi0")
    a.nop(2)
    a.label(f"broad{j}")
    a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    # the line between: h = B[v] + (B[v + 1] - B[v]) (2048 t % 16, 0)
    for r, at in enumerate((BR, BR + 64, h_at, RAMPV)):
        a.mov32_r(at, r)
    a.mov32_r(256, "s1")
    a.nop(3)
    a.vlddw(3, "vi11")
    a.nop(2)

    def line(k):
        x = k.ld(0)
        k.st(k.alu("vadd16", x, k.mul(k.alu("vsub16", k.ld(1), x), "vi11")), 2)
    MSched.modes = {2: "s1"}
    try:
        piped(a, MSched, f"line{j}", VECS, line, wk.free("vi11"), 6)
    finally:
        MSched.modes = {}


def program(MSched, slots):
    a = ca.CevaAsm(base.PMEM_BASE)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(3, "vmsn0")
    a.nop(3)
    info = {}
    emit_pair_body(a, MSched, slots, info)
    a.label("done")
    a.halt()
    a.nop(4)
    _, words = a.finalize()
    return a, words, info


def emit_believed(a) -> None:
    """40 MHz: how much a noisy pair is believed (ml_bank.c mb_believed()). a3 the gains' sum (stays), a6 kq; the noise at SC + 8, the quietest pair's levels
    since the group began at LEAST, those of the group before behind it"""
    a.mov32_r(WAY, 1)
    a.mov32_d(16, 8)
    a.nop(3)
    a.ldw(1, 7)
    a.nop(5)
    a.sub(8, 7, 7)
    a.nop(5)
    wk.if_zero(a, 7, "believed_done")   # emit_steady()'s way: none of this
    a.mov32_r(SC + 8, 1)
    a.mov32_d(0, 5)
    a.nop(3)
    a.ldw(1, 4)
    a.nop(5)
    a.shift(4, NOISY, 4, logical=True)
    a.nop(5)
    # a5 = n, how many of six levels, each half of the one before, the noise is over
    wk.repeat(a, 6, "levels_end")
    a.sub(3, 4, 7)
    a.shift(4, -1, 4, logical=True)
    a.nop(5)
    a.shift(7, -31, 7, logical=True)
    a.nop(5)
    a.add(5, 7, 5)
    a.nop(4)
    a.label("levels_end")
    a.nop(1)
    a.nop(2)
    a.mov32_r(LEAST, 1)
    a.nop(3)
    a.ldw(1, 8)
    a.nop(5)
    a.sub(5, 8, 7)
    a.nop(5)
    a.shift(7, -31, 9)
    a.nop(5)
    a.band(7, 9)
    a.nop(5)
    a.add(8, 9, 8)
    a.nop(5)
    a.stw(8, 1, post_inc=True)
    a.nop(3)
    a.ldw(1, 8)
    a.nop(5)
    a.sub(5, 8, 7)                      # a7 = n - floor: so many halvings if the floor is 0
    a.nop(5)
    wk.if_zero(a, 8, "believed_go")
    a.sub_imm(7, 1, 9)                  # else 1 up to one level above it, and from two levels on one more than those
    a.mov32_d(0, 8)
    a.nop(5)
    a.shift(9, -31, 10)
    a.nop(5)
    a.band(9, 10)
    a.nop(5)
    a.sub(9, 10, 9)
    a.nop(5)
    a.sub(8, 9, 8)
    a.nop(5)
    a.shift(8, -31, 8, logical=True)
    a.nop(5)
    a.add(8, 9, 7)
    a.nop(5)
    a.add_imm(7, 1, 7)
    a.nop(5)
    a.label("believed_go")
    a.nop(1)
    wk.if_zero(a, 7, "believed_done")
    a.sub_imm(7, 1, 7)
    a.nop(7)
    a.mov_lci0(7)
    a.nop(3)
    a.loops = getattr(a, "loops", []) + [("halves_end", a.pc)]
    a.bkrep("halves_end")
    a.shift(6, -1, 8)
    a.nop(5)
    a.sub(6, 8, 6)
    a.nop(9)
    a.label("halves_end")
    a.nop(1)
    a.nop(2)
    a.label("believed_done")
    a.nop(1)


def emit_steady(a) -> None:
    """40 MHz, if the job says so (WAY): a burst's pairs all have the scale of the one with the least gain so far (ml_bank.c mb_steady()). a3 the gains' sum: in the pair's,
    out the least of the burst; that is kept at STEADY, 0 before the burst's first pair"""
    a.mov32_r(WAY, 1)
    a.nop(3)
    a.ldw(1, 7)
    a.nop(5)
    wk.if_zero(a, 7, "steady_not")
    a.mov32_r(STEADY, 1)
    a.nop(3)
    a.ldw(1, 5)
    a.nop(5)
    wk.if_zero(a, 5, "steady_first")
    a.sub(5, 3, 7)                      # least - sum: if that is below 0, on top of the sum
    a.nop(5)
    a.shift(7, -31, 8)
    a.nop(5)
    a.band(7, 8)
    a.nop(5)
    a.add(3, 8, 3)
    a.nop(5)
    a.label("steady_first")
    a.nop(1)
    a.stw(3, 1)
    a.nop(3)
    a.label("steady_not")
    a.nop(1)


def emit_pair_body(a, MSched, slots, info: dict) -> None:
    """The pair job from the rows at Y0, Y1 and the masks at M0, M1 (channel tables at TAB) to the six rows at OUT (dsp/moonlight/ml_dsp_build.py
    puts this in the Moonlight image)"""
    # ---- the channels of both rows, both parities
    a.label("chan")
    for j in range(4):
        channel(a, MSched, j, (Y0, Y1)[j // 2], H + 64 * slots[j])
    a.label("chan_end")
    sum_words(a, Z, 24, "noise_end")
    a.mov32_r(SC + 8, 1)
    a.nop(3)
    a.stw(3, 1)
    a.vlbf(5, "vps0")                   # products >> 12
    a.nop(3)

    # ---- pass 1: Alamouti sums' conjugates and gains
    for r, at in enumerate((Y0, Y1, M0, M1, H, Z, G)):
        a.mov32_r(at, r)
    a.nop(3)

    def one(k):
        y0, y1, m0, m1 = k.ld(0), k.ld(1), k.ld(2), k.ld(3)
        ha, hb, ga, gb = k.ld(4), k.ld(4), k.ld(4), k.ld(4)
        u = k.alu("vsub16", k.alu("vxor", y0, m0), m0)
        v = k.alu("vsub16", k.alu("vxor", y1, m1), m1)
        k.st(k.alu("vadd16", k.mul(ha, u), k.mul(v, gb)), 5)
        k.st(k.alu("vsub16", k.mul(hb, u), k.mul(v, ga)), 5)
        k.st(k.alu("vadd16", k.mul(ha, ha), k.mul(gb, gb)), 6)
        k.st(k.alu("vadd16", k.mul(hb, hb), k.mul(ga, ga)), 6)
    a.label("pass1")
    info["pass1"] = piped(a, MSched, "pass1_end", VECS, one, wk.REGS, 6)

    # ---- the gains summed: 32-bit words (the high half is 0)
    a.label("sum")
    sum_words(a, G, 2 * VECS, "sum_end")
    # ---- the scale: a4 = max(sum >> 4, FLOOR); a6 = NUM / a4 (bb's sub_divide, here inline)
    a.label("scale")
    if WIDE:
        emit_steady(a)
    a.shift(3, -4, 4, logical=True)
    a.mov32_d(FLOOR, 7)
    a.nop(5)
    a.sub(4, 7, 8)
    a.sub(7, 4, 9)
    a.nop(5)
    a.shift(8, -31, 8)
    a.nop(5)
    a.band(8, 9)
    a.nop(5)
    a.add(4, 9, 4)
    a.mov32_d(NUM >> 15, 5)
    a.mov32_d((NUM & 0x7FFF) << 17, 10)
    a.mov32_d(0, 6)
    a.nop(5)
    wk.repeat(a, 15, "divide_end")
    a.shift(10, -31, 9, logical=True)
    a.add(5, 5, 5)
    a.add(6, 6, 6)
    a.nop(5)
    a.add(5, 9, 5)
    a.add(10, 10, 10)
    a.nop(5)
    a.sub(5, 4, 7)
    a.nop(5)
    a.shift(7, -31, 8)
    a.nop(5)
    a.add_imm(6, 1, 6)
    a.mov_a_to_a(9, 8)
    a.nop(5)
    a.band(4, 9)
    a.add(6, 8, 6)
    a.nop(5)
    a.add(7, 9, 5)
    a.nop(4)
    a.label("divide_end")
    a.nop(1)
    a.nop(2)
    if WIDE:
        emit_believed(a)
    # a noisy pair is believed less: kq halved for each of four levels its noise is over (mb_pair()). a3 the gains' sum, a4 the noise << 7..4
    if not WIDE:
        a.mov32_r(SC + 8, 1)
        a.nop(3)
        a.ldw(1, 4)
        a.nop(5)
        a.shift(4, NOISY, 4, logical=True)
        a.nop(5)
    for _ in range(0 if WIDE else 4):
        a.sub(3, 4, 7)
        a.shift(6, -1, 8)
        a.nop(5)
        a.shift(7, -31, 7)
        a.nop(5)
        a.band(7, 8)
        a.shift(4, -1, 4, logical=True)
        a.nop(5)
        a.sub(6, 8, 6)
        a.nop(5)
    a.mov32_r(SC, 1)
    a.nop(3)
    a.stw(6, 1, post_inc=True)
    a.stw(3, 1)
    # the constants: vi9 = -kq, vi10 = (kq, kq), vi11 = 632, vi8 = 0, vi0 / vi1 = +-SOFT; vc0 = -1
    a.mov32_d(0, 7)
    a.mov32_d(0xFFFF, 8)
    a.nop(5)
    a.sub(7, 6, 7)
    a.nop(5)
    a.band(8, 7)
    a.shift(6, 16, 8)
    a.nop(5)
    a.add(6, 8, 8)
    a.nop(5)
    bb.wk.fill(a, 7, "vi9")
    bb.wk.fill(a, 8, "vi10")
    wk.fill_const(a, 632, "vi11")
    wk.fill_const(a, 1983 | 1983 << 16 if WIDE else 2000 | 2000 << 16, "vi0")
    wk.fill_const(a, 0xF830F830, "vi1")
    a.vxor("vi8", "vi8", "vi8")
    a.vmovi(-1, 0)
    a.vlbf(9, "vps0")                   # products >> 10
    a.nop(3)

    # ---- pass 2: soft values of both streams
    for r, at in enumerate((Z, G) + tuple(OUT + ROW_OUT * i for i in range(6))):
        a.mov32_r(at, r)
    a.nop(3)

    def two(k):
        for s in range(2):
            zc, g = k.ld(0), k.ld(1)
            w = k.mul(zc, "vi9")
            b4 = k.mul(k.mul(g, "vi10", conj=False), "vi11")
            a_ = k.alu("vmax16", w, k.alu("vsub16", "vi8", w))
            size = k.alu("vsub16", a_, b4)
            ns = k.alu("vsub16", "vi8", size)
            c = k.alu("vsub16", k.shr(b4, 0), k.alu("vmax16", size, ns))
            for j, x in enumerate((w, ns, c)):
                k.st(k.alu("vmin16", k.alu("vmax16", x, "vi1"), "vi0"), 2 + 3 * s + j)

    def packed(k):
        """as two(), the three values of I and of Q in five bits each: (value + 2112) >> 7, the second 5 up, the third 10"""
        for s in range(2):
            zc, g = k.ld(0), k.ld(1)
            w = k.mul(zc, "vi9")
            b4 = k.mul(k.mul(g, "vi10", conj=False), "vi11")
            a_ = k.alu("vmax16", w, k.alu("vsub16", "vi8", w))
            size = k.alu("vsub16", a_, b4)
            ns = k.alu("vsub16", "vi8", size)
            c = k.alu("vsub16", k.shr(b4, 0), k.alu("vmax16", size, ns))
            f = [k.shr(k.alu("vadd16", k.alu("vmin16", k.alu("vmax16", x, "vi1"), "vi0"), "vo3"), 1) for x in (w, ns, c)]
            k.st(k.alu("vadd16", k.alu("vadd16", f[0], k.shr(f[1], 2)), k.shr(f[2], 3)), 2 + s)
    a.label("pass2")
    if WIDE:
        wk.fill_const(a, 2112 | 2112 << 16, "vo3")
        for v, vc in ((-1, 0), (-7, 1), (5, 2), (10, 3)):      # vc0 again: the fill goes through it
            a.vmovi(v, vc)
        a.nop(3)
        info["pass2"] = piped(a, MSched, "pass2_end", VECS, packed, ["vi2", "vi3", "vi4", "vi5", "vi6", "vi7", "vo0", "vo1", "vo2"], 2)
        return
    info["pass2"] = piped(a, MSched, "pass2_end", VECS, two, ["vi2", "vi3", "vi4", "vi5", "vi6", "vi7", "vo0", "vo1", "vo2", "vo3"], 2)


ROW_OUT = 0x2000


def vec_major(words: list[int], per: int) -> list[int]:
    """[tone][per] to [vector][per][16]"""
    out = [0] * len(words)
    for t in range(TONES):
        for j in range(per):
            out[((t // 16) * per + j) * 16 + t % 16] = words[t * per + j]
    return out


def program_rows(MSched):
    """A burst's first row: its power (|y|^2 >> 16 summed), the shift up that brings that into [2^13, 2^15), and the row shifted
    (mb_symbol()'s). Row at Y0, shifted to Y1; power and shift to SC."""
    a = ca.CevaAsm(base.PMEM_BASE)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(0, "vps0")                   # products >> 16
    a.vlbf(3, "vmsn0")
    a.nop(3)
    a.mov32_r(Y0, 0)
    a.mov32_r(Z, 1)
    a.nop(3)

    def sq(k):
        x = k.ld(0)
        k.st(k.mul(x, x), 1)
    piped(a, MSched, "squares", VECS, sq, wk.REGS, 6)
    sum_words(a, Z, VECS, "power_end")
    # up = -2 + the number of u in -2..5 with power < 2^(13 - 2 u)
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
    a.mov32_r(SC, 1)
    a.nop(3)
    a.stw(3, 1, post_inc=True)
    a.stw(6, 1)
    a.mov_a_to_a(0, 6)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.mov32_r(Y0, 0)
    a.mov32_r(Y1, 1)
    a.nop(3)
    piped(a, MSched, "shifted", VECS, lambda k: k.st(k.shr(k.ld(0), 0), 1), wk.REGS, 6)
    a.label("done")
    a.halt()
    a.nop(4)
    _, words = a.finalize()
    return a, words


def rows_main(MSched, path: str) -> int:
    a, words = program_rows(MSched)
    data = open(path, "rb").read()
    rec = 8 + 8 * TONES
    bad_all, ups = 0, {}
    for i in range(len(data) // rec):
        power, up = struct.unpack_from("<Ii", data, i * rec)
        raw = data[i * rec + 8:i * rec + 8 + 4 * TONES]
        want = data[i * rec + 8 + 4 * TONES:(i + 1) * rec]
        sim = bb.Aligned(words, base_addr=base.PMEM_BASE, strict_timing=True)
        sim.load_bytes(Y0, raw)
        sim.run(start_addr=base.PMEM_BASE, stop_at={a.labels["done"]}, max_packets=100_000)
        got_p, got_up = sim.read_u32(SC), struct.unpack("<i", struct.pack("<I", sim.read_u32(SC + 4)))[0]
        ok = got_p == power and got_up == up and sim.dump_bytes(Y1, 4 * TONES) == want
        bad_all += not ok
        ups[up] = ups.get(up, 0) + 1
        if not ok:
            print(f"row {i}: power {got_p} / {power}, up {got_up} / {up}, row {'same' if sim.dump_bytes(Y1, 4 * TONES) == want else 'DIFFERS'}")
    n = len(data) // rec
    print(f"{n - bad_all} of {n} first rows bit for bit (power, shift, row); shifts seen {dict(sorted(ups.items()))}; {sim.pkt} packets "
          f"= {sim.pkt / 832:.1f} us")
    # the other shifts: the first row made louder and quieter, the results by mb_symbol()'s arithmetic written out here
    s16 = lambda v: (v & 0xFFFF) - ((v & 0x8000) << 1)
    syn_bad, syn_ups = 0, {}
    base_row = struct.unpack(f"<{2 * TONES}h", data[8:8 + 4 * TONES])
    for k in (-5, -4, -3, -2, -1, 1, 2, 3):
        row = [max(-32768, min(32767, int(v * 2.0 ** k))) for v in base_row]
        power = sum(((row[2 * t] * row[2 * t] + row[2 * t + 1] * row[2 * t + 1]) >> 16) & 0xFFFF for t in range(TONES))
        up = -2
        while up < 6 and power << (2 * (up + 3)) < 1 << 19:
            up += 1
        want = [s16(v << up) if up >= 0 else v >> -up for v in row]
        sim = bb.Aligned(words, base_addr=base.PMEM_BASE, strict_timing=True)
        sim.load_bytes(Y0, struct.pack(f"<{2 * TONES}h", *row))
        sim.run(start_addr=base.PMEM_BASE, stop_at={a.labels["done"]}, max_packets=100_000)
        got_up = struct.unpack("<i", struct.pack("<I", sim.read_u32(SC + 4)))[0]
        ok = sim.read_u32(SC) == power and got_up == up and list(struct.unpack(f"<{2 * TONES}h", sim.dump_bytes(Y1, 4 * TONES))) == want
        syn_bad += not ok
        syn_ups[up] = syn_ups.get(up, 0) + 1
    print(f"{8 - syn_bad} of 8 made-up rows bit for bit; shifts {dict(sorted(syn_ups.items()))}")
    return 1 if bad_all or syn_bad else 0


def sum_words(a, at: int, vecs: int, label: str) -> None:
    """a3 = the 32-bit words of `vecs` vectors at `at` summed (uses vo0, vo1, vi0, vi1, a2, a4)"""
    a.mov32_r(at, 0)
    a.mov32_r(64, "s0")
    a.nop(3)
    a.vxor("vo0", "vo0", "vo0")
    a.vxor("vo1", "vo1", "vo1")
    a.nop(2)
    wk.repeat(a, vecs // 2, label)
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vadd32("vo0", "vi0", "vo0")
    a.label(label)
    a.vadd32("vo1", "vi1", "vo1")
    a.nop(2)
    a.nop(2)
    a.vadd32("vo0", "vo1", "vo0")
    a.mov32_r(SUMV, 1)
    a.nop(3)
    a.vstdw("vo0", 1, mode="none")
    a.nop(3)
    a.mov32_r(SUMV, 2)
    a.mov32_d(0, 3)
    a.nop(5)
    if WIDE:                            # (as a loop, for room in the image; its body has to be 16 packets or more)
        wk.repeat(a, 16, label + "_16")
        a.ldw(2, 4, post_inc=True)
        a.nop(5)
        a.add(3, 4, 3)
        a.nop(9)
        a.label(label + "_16")
        a.nop(1)
        a.nop(2)
        return
    for _ in range(16):
        a.ldw(2, 4, post_inc=True)
        a.nop(5)
        a.add(3, 4, 3)
        a.nop(5)


def main() -> int:
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = dict(x[2:].split("=", 1) for x in sys.argv[1:] if x.startswith("--") and "=" in x)
    MSched = setup(args[0])
    if "--rows" in sys.argv:
        return rows_main(MSched, args[1])
    progs = {}
    data = open(args[1], "rb").read()
    rec = 16 + 4 * TONES * 18 + 4 * 4 * (96 + 96 + 112 + 112)
    n, first = len(data) // rec, int(opt.get("from", 0))
    n = min(n - first, int(opt.get("pairs", n)))
    bad_all, packets = 0, []
    for i in range(first, first + n):
        r = data[i * rec:(i + 1) * rec]
        p, sym, kq, gsum = struct.unpack_from("<4i", r)
        w = list(struct.unpack_from(f"<{TONES * 18}I", r, 16))
        y0, y1, m, hh = w[0:TONES], w[TONES:2 * TONES], w[2 * TONES:4 * TONES], w[4 * TONES:8 * TONES]
        z, g, out = w[8 * TONES:10 * TONES], w[10 * TONES:12 * TONES], w[12 * TONES:18 * TONES]
        tabs = struct.unpack_from(f"<{4 * 416}I", r, 16 + 4 * TONES * 18)
        pa = int(p % 3 != 2)
        slots = tuple(2 * (j // 2) + (j % 2 != (pa if j < 2 else 1 - pa)) for j in range(4))
        if slots not in progs:
            progs[slots] = program(MSched, slots)
            print(f"program for channel slots {slots}: {len(progs[slots][1])} words")
        a, words, info = progs[slots]
        sim = bb.Aligned(words, base_addr=base.PMEM_BASE, strict_timing=True)
        for j in range(4):
            tone, mask, before, frac = (tabs[416 * j + o:416 * j + o + c] for o, c in ((0, 96), (96, 96), (192, 112), (304, 112)))
            y = (Y0, Y1)[j // 2]
            tb = TAB + 0x800 * j
            sim.load_bytes(tb, struct.pack("<96I", *(y + 4 * t for t in tone)))
            sim.load_bytes(tb + 0x200, struct.pack("<96I", *mask))
            sim.load_bytes(tb + 0x400, struct.pack("<112I", *(C_ + 4 * b for b in before)))
            sim.load_bytes(tb + 0x600, struct.pack("<112I", *frac))
        sim.load_bytes(RAMPV, struct.pack("<16I", *(2048 * i for i in range(16))))
        pack = lambda ws: struct.pack(f"<{len(ws)}I", *ws)
        for at, ws in ((Y0, y0), (Y1, y1), (M0, m[:TONES]), (M1, m[TONES:])):
            sim.load_bytes(at, pack(ws))
        at, parts = base.PMEM_BASE, []
        for label in ("chan_end", "sum", "pass2", "done"):
            before = sim.pkt
            sim.run(start_addr=at, stop_at={a.labels[label]}, max_packets=200_000)
            parts.append(sim.pkt - before)
            at = a.labels[label]
        got = lambda at, cnt: list(struct.unpack(f"<{cnt}I", sim.dump_bytes(at, 4 * cnt)))
        checks = [("H", got(H, 4 * TONES), vec_major(hh, 4)), ("Z", got(Z, 2 * TONES), vec_major(z, 2)), ("G", got(G, 2 * TONES), vec_major(g, 2))]
        checks.append(("kq", [sim.read_u32(SC)], [kq]))
        checks.append(("gain sum", [sim.read_u32(SC + 4)], [gsum & 0xFFFFFFFF]))
        for s in range(2):
            for k in range(3):
                checks.append((f"plane {k} stream {s}", got(OUT + ROW_OUT * (3 * s + k), TONES), out[(3 * s + k) * TONES:(3 * s + k + 1) * TONES]))
        bad = [(name, sum(x != y for x, y in zip(g_, e_)), next(j for j, (x, y) in enumerate(zip(g_, e_)) if x != y))
               for name, g_, e_ in checks if g_ != e_]
        bad_all += bool(bad)
        packets.append(sim.pkt)
        print(f"pair {p} (row {sym} of its bank): kq {kq}, {sim.pkt} packets (channels {parts[0]}, pass 1 {parts[1]}, sum and scale {parts[2]}, pass 2 {parts[3]}), " + ("bit for bit" if not bad else
              "DIFFERS: " + ", ".join(f"{nm} {c} words, first at {j}" for nm, c, j in bad)))
    print(f"{n - bad_all} of {n} pairs bit for bit; packets {min(packets)}..{max(packets)} "
          f"= {max(packets) / 832:.1f} us at 832 M packets/s for two symbols")
    return 1 if bad_all else 0


if __name__ == "__main__":
    sys.exit(main())
