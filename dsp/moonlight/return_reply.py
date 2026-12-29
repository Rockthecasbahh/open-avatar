"""The VRX's reply (return link), from tone signs to message bytes. Used by return_link.py --messages.
Found from our recordings, 2026-12-25 (docs/return-link.md). SPDX-License-Identifier: AGPL-3.0-or-later

Layers, from the air inwards:
  tone signs   bit ^= seq[tone + 218 - symbol]                  (tone -216..216, no 0; symbol 0..5; fpvOS's SIGN_AT is 218 too)
  training     its tones are seq[tone + 99] below DC, seq[tone + 98] above; the same in every burst seen
  pilots       every ninth tone, class 8, 5, 2, 8, 5, 2; bit 0
  placement    a 576-bit code word goes to air in 4 sets (waiting) or 2 sets (linked) of 144 or 288; see place()
  code         802.16e rate 1/2, z = 24 (fpvOS's ar8030_ldpc_encode_short); the 288 check bits are sent inverted
  whitening    the 288 message bits ^ ar8030_data_scrambler()
"""
import re
from pathlib import Path
import numpy as np

N = 2047
TONES = np.r_[-216:0, 1:217]
CLASS = (8, 5, 2, 8, 5, 2)
ROOT = Path(__file__).resolve().parent.parent.parent

def _lfsr(start, taps, n):
    x = np.zeros(n, np.uint8); x[:len(start)] = start
    for i in range(len(start), n):
        for t in taps: x[i] ^= x[i - t]
    return x

SEQ = _lfsr([0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0], (11, 2), N)          # ar8030_tone_signs()'s sequence
WHITE = _lfsr([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1], (15, 14), 288)  # ar8030_data_scrambler()
WHITE2 = _lfsr([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1], (15, 14), 576)[288:]   # continued, for the second word
TRAIN = SEQ[(TONES + np.where(TONES < 0, 99, 98)) % N]
SIGN = np.array([SEQ[(TONES + 218 - s) % N] for s in range(6)])
PILOT = np.array([np.mod(TONES, 9) == CLASS[s] for s in range(6)])

def _table(name):
    src = re.sub(r'/\*.*?\*/', '', (ROOT / 'service/ar8030_ldpc.c').read_text(), flags=re.S)
    return np.array([int(x) for x in re.findall(r'-?\d+', re.search(name + r'\[[^=]*=\s*\{(.*?)\n\};', src, re.S).group(1))])

THIRD = _table('k_in_third')                 # 768 places
BASE = _table('k_base').reshape(12, 24)
ROWS_U = [11, 12, 13, 14, 15, 0, 1, 2, 7, 8, 9, 10]

def place(s):
    """Set s (0..3) of a code word: for each of THIRD's 768 places its bit on air among 2304 data bits (6 x 384), or -1.
    Air row = 48 bits; the set's 12 rows are three half-symbols; row i takes THIRD's row (u - 5k) mod 16 at column k."""
    at = np.full(768, -1); rows = [r for h in ((0, 1, 3), (2, 4, 5))[s % 2] for r in range(4 * h, 4 * h + 4)]
    for i in range(12):
        u = ROWS_U[i] if s % 2 == 0 else ROWS_U[(i + 4) % 12]
        for k in range(48): at[THIRD[((u - 5 * k) % 16) * 48 + k]] = 1152 * (s // 2) + rows[i] * 48 + k
    return at[at >= 0]                        # 576 places, four (or two) in a row hold copies of one code bit

AIR = [place(s) for s in range(4)]

def checks(word):
    """802.16e rate-1/2 checks at z = 24 (shift = base * 24 // 96); 0 for each check that holds."""
    x = word.reshape(24, 24); out = []
    for r in range(12):
        a = np.zeros(24, np.uint8)
        for c in range(24):
            if BASE[r, c] >= 0: a ^= np.roll(x[c], -(BASE[r, c] * 24 // 96))
        out.append(a.any())
    return np.array(out)

def data_bits(z_bits):
    """z_bits [6, 432]: 1 where a tone, divided by the training tone, came out negative. -> 2304 bits, pilots out, signs off."""
    d = z_bits ^ SIGN ^ TRAIN
    d = d ^ d[np.arange(6), PILOT.argmax(1)][:, None]   # pilots are 0: also settles each symbol's sign
    return np.concatenate([d[s, ~PILOT[s]] for s in range(6)]), int(sum(len(set(d[s, PILOT[s]].tolist())) - 1 for s in range(6)))

def decode(z_bits):
    """-> dict(kind, message (288 bits), ok (all checks hold), bad_pilots, copies_agree, rest (symbols 4-6 when linked))"""
    b, bad = data_bits(z_bits)
    for kind, sets, rep in (('waiting', 4, 4), ('linked', 2, 2)):
        parts = [b[AIR[s]].reshape(-1, rep) for s in range(sets)]
        agree = all((p == p[:, :1]).all() for p in parts)
        if agree or kind == 'linked':
            word = np.concatenate([p[:, 0] for p in parts]) ^ np.r_[np.zeros(288, np.uint8), np.ones(288, np.uint8)]
            out = dict(kind=kind, message=word[:288] ^ WHITE, ok=not checks(word).any(), bad_pilots=bad,
                       copies_agree=agree, rest=b[1152:] if kind == 'linked' else None, message2=None, ok2=None)
            if kind == 'linked':   # the second word (symbols 4-6): its own code word, the scrambler continued at bit 288
                p2 = [b[AIR[2 + s]].reshape(-1, 2) for s in range(2)]
                w2 = np.concatenate([q[:, 0] for q in p2]) ^ np.r_[np.zeros(288, np.uint8), np.ones(288, np.uint8)]
                out.update(message2=w2[:288] ^ WHITE2, ok2=not checks(w2).any() and all((q == q[:, :1]).all() for q in p2))
            return out
