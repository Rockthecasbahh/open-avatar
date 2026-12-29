"""Reference for test/ml_burst_test.c: 130 cycles of dsp/moonlight/link_seq.py (20 waiting, then the VTX heard), messages and 11.2 MS/s bursts.
  python dsp/moonlight/ml_burst_ref.py OUT.bin     OUT: per cycle: kind (int32), message 36 bytes, 10,512 x complex64. SPDX-License-Identifier: AGPL-3.0-or-later"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import link_seq as L, ml_tables as T
pre, train, _ = T.tables()
v = L.Vrx(); v.quality = b'\xa0\x69'
with open(sys.argv[1], 'wb') as f:
    for n in range(130):
        if n == 20: v.heard(bytes.fromhex('1902abcd'))
        m, kind = v.next(1000000 + 7163 * n, b'\xa0\x69')
        f.write(np.int32(kind == 'linked').tobytes()); f.write(m)
        f.write(T.wave11(m, kind, pre, train).astype(np.complex64).tobytes())
