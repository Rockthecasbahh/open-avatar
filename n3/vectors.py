#!/usr/bin/env python3
"""Encode N3 offline playback vectors with Pillow and FFmpeg (libx264/libx265)."""
# SPDX-License-Identifier: AGPL-3.0-or-later
import argparse
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib

from PIL import Image, ImageDraw, ImageFont

FPS = 60
COUNT = 2 * FPS
GOP = 30


def frames(codec, width, height):
    image = Image.new('RGB', (width, height), '#0b1528')
    draw = ImageDraw.Draw(image)
    label = ImageFont.load_default(size=34)
    digits = ImageFont.load_default(size=60)
    name = ('H.264', 'HEVC')[codec]
    draw.text((64, 72), f'N3    {name}    {width}x{height}    {FPS} FPS',
              fill='white', font=label, anchor='lm')
    draw.rectangle((60, 124, 323, 163), outline='#36e3db', width=2)
    draw.text((width - 370, 72), 'TIMECODE', fill='#36e3db', font=label, anchor='rm')
    draw.text((width - 64, 72), 'FRAME', fill='#36e3db', font=label, anchor='rm')

    # Three parallax layers. Each strip travels exactly one period in two seconds.
    skyline = (5, 2, 4, 7, 3, 5, 6, 2, 3, 8, 4, 6)
    layers = ((4, 12, '#4388a7'), (8, 7, '#21507b'), (16, 2, '#0b203c'))
    horizon = 192
    unit = (height - horizon) // 22
    for n in range(COUNT):
        draw.rectangle((width - 800, 104, width, 180), fill='#0b1528')
        tc = f'00:00:{n // FPS:02d}:{n % FPS:02d}'
        draw.text((width - 370, 144), tc, fill='white', font=digits, anchor='rm')
        draw.text((width - 64, 144), f'{n:03d}', fill='#ffca55', font=digits, anchor='rm')
        for bit in range(8):
            x = 64 + bit * 32
            color = 'white' if n & (128 >> bit) else 'black'
            draw.rectangle((x, 128, x + 31, 159), fill=color)

        draw.rectangle((0, horizon, width, height), fill='#83ede1')
        r = 4 * unit
        x = 3 * width // 4
        draw.ellipse((x - r, horizon + unit, x + r, horizon + unit + 2 * r), fill='#fff4a8')
        for speed, base, color in layers:
            step = speed * COUNT // len(skyline)
            offset = speed * n
            for i in range(offset // step, (width + offset - 1) // step + 1):
                x = i * step - offset
                y = height - unit * (base + skyline[i % len(skyline)])
                draw.rectangle((x, y, x + step - 1, height), fill=color)
                if base == 2:
                    for row in range(y + 20, height - 24, 40):
                        draw.rectangle((x + 16, row, x + step - 17, row + 9), fill='#ffca55')
        yield image.tobytes()


def encode(codec, width, height):
    params = f'aud=1:repeat-headers=1:keyint={GOP}:scenecut=0:open-gop=0:bframes=0'
    if codec == 0:
        encoder = ['-c:v', 'libx264', '-preset', 'veryfast', '-threads', '2',
                   '-x264-params', params]
    else:
        encoder = ['-c:v', 'libx265', '-preset', 'ultrafast', '-x265-params',
                   params + ':pools=none:frame-threads=1:wpp=0:log-level=error']
    cmd = ['ffmpeg', '-v', 'error', '-filter_threads', '1', '-f', 'rawvideo',
           '-pix_fmt', 'rgb24', '-s:v', f'{width}x{height}', '-r', str(FPS), '-i', 'pipe:0',
           '-vf', 'scale=out_color_matrix=bt709:out_range=tv,format=yuv420p',
           '-color_range', 'tv', '-colorspace', 'bt709', '-color_primaries', 'bt709',
           '-color_trc', 'bt709', *encoder, '-crf', '23', '-f', ('h264', 'hevc')[codec], 'pipe:1']
    # Spool only the compressed stream so encoder output cannot block stdin.
    with tempfile.TemporaryFile() as stream:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=stream) as proc:
            with proc.stdin:
                for frame in frames(codec, width, height):
                    proc.stdin.write(frame)
            if proc.wait():
                raise subprocess.CalledProcessError(proc.returncode, cmd)
        stream.seek(0)
        return stream.read()


def access_units(data, codec):
    # Annex B: AUD starts each AU; IDR and parameter sets must be in-band.
    if codec == 0:
        aud, headers, idrs, inter = 9, [7, 8], {5}, {1}
    else:
        aud, headers, idrs, inter = 35, [32, 33, 34], {19, 20}, {0, 1}
    units = []
    for match in re.finditer(rb'\x00\x00\x00?\x01(.)', data, re.DOTALL):
        byte = match[1][0]
        kind = (byte >> 1) & 63 if codec else byte & 31
        if kind == aud:
            units.append((match.start(), []))
        elif not units:
            raise ValueError('NAL before first AUD')
        else:
            units[-1][1].append(kind)
    if len(units) != COUNT or units[0][0] != 0:
        raise ValueError(f'expected {COUNT} AUD-delimited frames, got {len(units)}')

    view = memoryview(data)
    for n, (start, kinds) in enumerate(units):
        end = units[n + 1][0] if n + 1 < COUNT else len(data)
        if end - start >= 1 << 20:
            raise ValueError(f'frame {n} exceeds AU limit')
        slices = [k for k in kinds if (k <= 31 if codec else 1 <= k <= 5)]
        idr = bool(slices) and slices[0] in idrs
        expected = idrs if idr else inter
        if not slices or not all(k in expected for k in slices) or idr != (n % GOP == 0):
            raise ValueError(f'unexpected picture at frame {n}: {kinds}')
        if idr and [k for k in kinds[:kinds.index(slices[0])] if k in headers] != headers:
            raise ValueError(f'missing or misordered IDR headers at frame {n}: {kinds}')
        yield view[start:end], idr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_directory', type=Path, metavar='OUTPUT_DIRECTORY')
    out = parser.parse_args().output_directory
    out.mkdir(parents=True, exist_ok=True)
    for codec, name in enumerate(('avc', 'hevc')):
        for width, height in ((1280, 720), (1920, 1080)):
            path = out / f'{name}{height}.avt'
            units = list(access_units(encode(codec, width, height), codec))
            with path.open('wb') as stream:
                stream.write(struct.pack('<4s5I', b'AVT1', codec, width, height, FPS, COUNT))
                for data, idr in units:
                    stream.write(struct.pack('<3I', len(data), idr, zlib.crc32(data)))
                    stream.write(data)
            print(f'{path}: {path.stat().st_size} bytes', flush=True)


if __name__ == '__main__':
    main()
