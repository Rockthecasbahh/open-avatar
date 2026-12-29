"""The VRX's side of linking, rebuilt from two recordings (link2: a known VTX switched on; pair1: pairing), as the goggles must send it: one 36-byte message and layout per cycle.
  python dsp/moonlight/link_seq.py --check FILE   compares the machine with a VRX's recorded messages, one a line
Cycle = 7,163.05 us, the VRX's own clock (it is the timing master: the VTX locks onto its beacon). See docs/protocol.md.
SPDX-License-Identifier: AGPL-3.0-or-later"""
import sys

OWN = bytes.fromhex('80060219' '021234')      # bytes 14-20: '80 06 02' and the VRX's address 19 02 12 34 (the VTX's 01 message names it)
SETTINGS = bytes.fromhex('abbf41')            # bytes 8-10 (link2, and pair1 after the pairing)
TO_02, TO_LINKED, TO_03, TO_04 = 6, 14, 59, 86   # cycles after the first reply that names the VTX (link2, 73.4301 s)

class Vrx:
    def __init__(self, own=OWN, settings=SETTINGS):
        self.own, self.settings, self.n, self.since, self.vtx = own, settings, 0, None, None

    def heard(self, vtx_address):
        """The VTX's 01 message named us (or, pairing, named ff ff ff ff and we are in pair mode): from the next cycle on we answer it."""
        if self.since is None: self.vtx, self.since = bytes(vtx_address), -1

    def next(self, clock_us, quality=b'\0\0'):
        """-> (message 36 bytes, 'waiting' | 'linked') for this cycle. clock_us: our microsecond clock at this burst."""
        m = bytearray(36); m[4] = (self.n & 31) << 3; m[8:11] = self.settings; m[13] = 2; m[14:21] = self.own
        if self.since is None:                                   # waiting: broadcast partner, our clock
            m[2:4] = b'\x1f\x48'; m[5], m[6], m[7] = 0x01, 0x02, 0x07; m[21:25] = b'\xff' * 4
            m[25] = 0x23; m[26:30] = (clock_us & 0xffffffff).to_bytes(4, 'little')
            kind = 'waiting'
        else:
            self.since += 1; k = self.since
            m[2:4] = b'\x16\xc8'; m[6] = 0x01; m[21:25] = self.vtx; m[11:13] = quality
            m[5] = (max(0, 15 - k) << 4) | 1                     # 15 cycles counting down after the VTX is first named
            m[7] = 0x07 if k < TO_02 else 0x02 if k < TO_03 else 0x03 if k < TO_04 else 0x04
            kind = 'linked' if k >= TO_LINKED else 'waiting'
        self.n += 1
        return bytes(m), kind

def check(path):
    rows = [l.split() for l in open(path) if len(l.split()) >= 33 and l.split()[2] == 'ok']
    first = next(i for i, r in enumerate(rows) if r[3 + 21:3 + 25] != ['ff'] * 4)
    v = Vrx(); v.n = int(rows[0][3 + 4], 16) >> 3; same = diff = 0; P = 0.00716305; t0 = float(rows[0][0])
    for i, r in enumerate(rows):
        n = round((float(r[0]) - t0) / P)                       # cycles from the first row (a few bursts are missing)
        while v.n - (int(rows[0][3 + 4], 16) >> 3) < n: v.next(0)   # skipped cycles still advance the machine
        if i == first: v.heard(bytes.fromhex(''.join(r[3 + 21:3 + 25])))
        rec = bytes.fromhex(''.join(r[3:33]))
        m, kind = v.next(int.from_bytes(rec[26:30], 'little') if rec[25] == 0x23 else 0, rec[11:13])
        if rec[2:4] == b'\x1f\xc8': continue                    # the occasional time stamp while linked: not made here
        if m[:30] == rec and kind == r[1]: same += 1
        else:
            diff += 1
            if diff <= 8: print(f'{r[0]} rec {r[1]:7s} {rec.hex(" ")}\n{"":8s} our {kind:7s} {m[:30].hex(" ")}')
    print(f'{same} of {same + diff} cycles identical (all 30 bytes and the layout; bytes 11-12 taken from the recording)')

if __name__ == '__main__' and sys.argv[1:2] == ['--check']: check(sys.argv[2])
