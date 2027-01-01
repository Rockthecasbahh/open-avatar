"""Verify live decoder output, never use screenshots as an input."""
# SPDX-License-Identifier: AGPL-3.0-or-later
from pathlib import Path
import json
import re
import struct
import subprocess
import sys
import tempfile

exe, target = sys.argv[1:]
out = Path(target)
assets = out / 'vectors'
results = []


def run(source, clip, mode, snap=None):
    with tempfile.TemporaryDirectory() as work:
        p = subprocess.run([exe, source, str(clip), mode, *([snap] if snap else [])], timeout=10,
                           cwd=work, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (out / f'{clip}-{mode}.log').write_text(p.stdout)
    lines = p.stdout.splitlines()
    print(clip, mode, *(s for s in lines if not s.startswith('VT_FRAME ')), sep='\n', flush=True)
    p.check_returncode()
    if mode in ('invalid', 'busy', 'slice', 'plane-busy', 'revoke', 'rival'):
        assert 'PASS ' in p.stdout
        return
    assert 'VT hardware=verified' in p.stdout
    if mode == 'loop':
        assert 'input=240 output=240' in p.stdout and 'errors=0 abort=0' in p.stdout
        assert 'decode_us n=240 ' in p.stdout and 'progress' not in p.stdout
        assert int(re.search(r'refresh=(\d+)', p.stdout)[1]) > 200
        return
    frames = [tuple(map(int, x.split()[1:])) for x in lines if x.startswith('VT_FRAME ')]
    expected = [n for n in range(6 if mode == 'back' else 120) if not (mode == 'crc' and 17 <= n < 30)]
    assert [n for n, _, _ in frames] == expected
    if mode == 'crc':
        assert 'crc=1 withheld=12 resumed=30' in p.stdout and any(n == 30 and t for n, _, t in frames)
    if mode == 'back':
        assert 'abort=1' in p.stdout
    values = {k: int(v) for k, v in re.findall(r'(\w+)=(\d+)', p.stdout)}
    cpu = list(map(int, re.findall(r'cpu_us=(\d+)', p.stdout)))
    assert values['errors'] == 0 and values['decoded'] == len(expected)
    # Nearest rank. Include startup in percentiles, no silently excluded outliers.
    def dist(xs):
        xs = sorted(xs)
        return [xs[(len(xs)*k-1)//100] for k in (50, 95, 100)]
    results.append(dict(clip=clip, mode=mode, decoded=len(frames), sink=values['output'],
                        missed_refresh=values['skip'], late=values['late'], simulated_refresh=values['refresh'],
                        vt_us=dist(d for _, d, _ in frames), sink_us=dist(t for _, _, t in frames if t),
                        process_cpu_pct=round((cpu[1]-cpu[0])*100/values['elapsed_us'], 2),
                        maxrss_kib=values['peak_rss_KiB']))


with tempfile.TemporaryDirectory() as td:
    tmp = Path(td)
    for reason in ('busy', 'plane-busy', 'revoke', 'rival'):
        run(assets, 0, reason)
    run(assets, 0, 'loop')
    for i, name in enumerate(('avc720', 'avc1080', 'hevc720', 'hevc1080')):
        path = assets / (name + '.avt')
        snap = tmp / 'decoded.nv12'
        run(assets, i, 'clean', snap)
        assert snap.stat().st_size == 1920*1080*3//2
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'nv12',
                        '-s', '1920x1080', '-colorspace', 'bt709', '-i', snap, '-frames:v', '1',
                        '-vf', 'scale=960:540:in_color_matrix=bt709', out / (name + '.png')], check=True)
        snap.unlink()
        bad = tmp / path.name
        data = bytearray(path.read_bytes())
        bad.write_bytes(data[:-1])
        run(tmp, i, 'invalid')
        offset = 24
        for _ in range(17):
            offset += 12 + struct.unpack_from('<I', data, offset)[0]
        data[offset + 12 + struct.unpack_from('<I', data, offset)[0]//2] ^= 0x40
        bad.write_bytes(data)
        run(tmp, i, 'crc')
        run(path, i, 'slice')
        run(assets, i, 'back')
        run(assets, i, 'restart')
(out / 'measurements.json').write_text(json.dumps(results, indent=2) + '\n')
print('PASS: 4 hardware streams, CRC recovery, damaged VT slices, Back, restart, refusal')
