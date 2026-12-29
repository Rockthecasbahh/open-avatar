"""Tables for building reply bursts on the goggles (fpvos_view ml-link): python dsp/moonlight/ml_tables.py OUT.bin [--check]
The tone bits of a burst are affine in its 288 message bits: bits = C0[kind] ^ sum of M[kind][j] over the message's set bits j
(whitening, the code, placement and tone signs are all linear). Samples at 11.2 MS/s: each symbol is a 1024-point inverse FFT
(the 5.6 MS/s symbol, oversampled exactly), the start part is the measured template resampled x2.
OUT, little endian: 'MLT1', then pre 1552 x complex64, train 1024 x complex64, then for waiting and linked:
C0 2592 bytes (one bit a byte, [symbol][tone]) and M 288 x 324 bytes (2592 bits each, packed MSB first). Tones: -216..216 without 0.
SPDX-License-Identifier: AGPL-3.0-or-later"""
import sys
from pathlib import Path
import numpy as np
from scipy.signal import resample_poly
sys.path.insert(0, str(Path(__file__).resolve().parent))
import return_gen as G
from return_reply import TONES, TRAIN

F2 = 1024

def sym11(bits):
    x = np.zeros(F2, np.complex128); x[TONES % F2] = 1 - 2.0 * bits; return np.fft.ifft(x) * 2   # same size as the 512-point one

def tables():
    pre = resample_poly(G.preamble().astype(np.complex128), 2, 1)
    out = {}
    for kind in ('waiting', 'linked'):
        c0 = G.tone_bits(bytes(36), kind).reshape(-1)
        M = np.zeros((288, 2592), np.uint8)
        for j in range(288):
            m = bytearray(36); m[j // 8] = 0x80 >> j % 8
            M[j] = G.tone_bits(bytes(m), kind).reshape(-1) ^ c0
        out[kind] = (c0, M)
    return pre, sym11(TRAIN), out

def wave11(message, kind, pre, train):
    t = G.tone_bits(message, kind); parts = [pre, train, train]
    for s in range(6): y = sym11(t[s]); parts += [y[-2 * G.CP:], y]
    return np.concatenate(parts)

if __name__ == '__main__':
    pre, train, tb = tables()
    with open(sys.argv[1], 'wb') as f:
        f.write(b'MLT1'); f.write(pre.astype(np.complex64).tobytes()); f.write(train.astype(np.complex64).tobytes())
        for kind in ('waiting', 'linked'):
            c0, M = tb[kind]; f.write(c0.astype(np.uint8).tobytes()); f.write(np.packbits(M, axis=1).tobytes())
    print(f'{sys.argv[1]}: pre {len(pre)}, train {len(train)}, two kinds x (2592 + 288 x 324) bytes')
    if '--check' in sys.argv:
        rng = np.random.default_rng(1)
        for kind in ('waiting', 'linked'):
            c0, M = tb[kind]; worst = 0
            for _ in range(20):                       # the affine rule against the generator itself
                m = rng.integers(0, 256, 36, dtype=np.uint8); m[30:] = 0 if kind == 'waiting' else m[30:]
                bits = np.unpackbits(m)[:288]; t = c0 ^ (bits @ M % 2).astype(np.uint8)
                worst = max(worst, int((t != G.tone_bits(bytes(m), kind).reshape(-1)).sum()))
            m = bytes.fromhex('00001fc800010104abbf41887c0280060219' '0212341902abcd23bbb5f154000000000000')
            w11, w5 = wave11(m, kind, pre, train), G.wave(m, kind).astype(np.complex128)
            d = w11[2 * G.PRE::2] - w5[G.PRE:]            # after the start part, the even samples are the 5.6 MS/s burst
            r = resample_poly(w5, 2, 1)[:len(w11)]
            e = 10 * np.log10(np.mean(np.abs(w11 - r) ** 2) / np.mean(np.abs(r) ** 2))
            print(f'{kind}: affine rule wrong bits (20 random messages) {worst}; even samples vs 5.6 MS/s burst max {np.abs(d).max():.1e}; '
                  f'vs the x2 resampled burst ml-reply sent {e:.1f} dB; {len(w11)} samples')
