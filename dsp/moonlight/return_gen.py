"""Makes the VRX's reply burst from its message bytes: the inverse of return_reply.decode().
  python dsp/moonlight/return_gen.py MESSAGE_HEX waiting|linked OUT.cf32     (complex64 at 5.6 MS/s, centre = the reply's carrier)
The start part (short preamble and what follows it, before the training) is a template measured from recordings
(preamble.npy); everything after it is computed from the bits.
SPDX-License-Identifier: AGPL-3.0-or-later"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from return_reply import TONES, TRAIN, SIGN, PILOT, AIR, BASE, WHITE, _lfsr, ROOT

FFT, CP = 512, 64
PRE = 776                                       # template samples before the training (more than the ~741 measured)
WHITE2 = _lfsr([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1], (15, 14), 576)[288:]   # the scrambler continued

def _h():
    H = np.zeros((288, 576), np.uint8)
    for r in range(12):
        for c in range(24):
            if BASE[r, c] >= 0:
                s = BASE[r, c] * 24 // 96
                for i in range(24): H[r * 24 + i, c * 24 + (i + s) % 24] = 1
    return H

def _gf2_inv(A):
    n = len(A); M = np.concatenate([A.copy(), np.eye(n, dtype=np.uint8)], 1)
    for c in range(n):
        p = c + np.flatnonzero(M[c:, c])[0]; M[[c, p]] = M[[p, c]]
        rows = np.flatnonzero(M[:, c]); rows = rows[rows != c]; M[rows] ^= M[c]
    return M[:, n:]

H = _h(); HM, HP_INV = H[:, :288], _gf2_inv(H[:, 288:])

def code_word(info):
    """288 message bits (already whitened) -> 576 bits as sent: message, then the inverted checks."""
    p = HP_INV.astype(np.int64) @ (HM.astype(np.int64) @ info % 2) % 2
    w = np.r_[info, p].astype(np.uint8); assert not (H.astype(np.int64) @ w % 2).any()
    return w ^ np.r_[np.zeros(288, np.uint8), np.ones(288, np.uint8)]

def tone_bits(message, kind):
    """message: 36 bytes (shorter is padded with 0). -> [6, 432] bits as sent on the tones (1 = -1), pilots and signs in."""
    m = np.unpackbits(np.frombuffer(bytes(message).ljust(36, b'\0'), np.uint8))
    word = code_word(m ^ WHITE); b = np.zeros(2304, np.uint8)
    if kind == 'waiting':
        for s in range(4): b[AIR[s]] = np.repeat(word[144 * s:144 * s + 144], 4)
    else:
        rest = code_word(WHITE2)                 # an empty data block
        for s in range(2): b[AIR[s]] = np.repeat(word[288 * s:288 * s + 288], 2)
        for s in range(2): b[AIR[2 + s]] = np.repeat(rest[288 * s:288 * s + 288], 2)
    t = np.zeros((6, 432), np.uint8)
    for s in range(6): t[s, ~PILOT[s]] = b[384 * s:384 * s + 384]
    return t ^ SIGN

def _symbol(bits):
    x = np.zeros(FFT, np.complex128); x[TONES % FFT] = 1 - 2.0 * bits; return np.fft.ifft(x)

def preamble():
    return np.load(Path(__file__).resolve().parent / 'preamble.npy')

def wave(message, kind, pre=None):
    """The whole burst, numpy ifft scale (a tone of size 1 per 512-point FFT bin). Training starts at PRE, data at PRE + 1024."""
    t = tone_bits(message, kind); tr = _symbol(TRAIN)
    parts = [preamble() if pre is None else pre, tr, tr]
    for s in range(6): y = _symbol(t[s]); parts += [y[-CP:], y]
    return np.concatenate(parts).astype(np.complex64)

if __name__ == '__main__':
    x = wave(bytes.fromhex(sys.argv[1]), sys.argv[2]); x.tofile(sys.argv[3]); print(len(x), 'samples at 5.6 MS/s')
