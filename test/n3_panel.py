"""Compare a full-resolution N3 write-back PNG to the original local AVT1 clip."""
# SPDX-License-Identifier: AGPL-3.0-or-later
import argparse
from pathlib import Path
import struct
import subprocess
import zlib

from PIL import Image, ImageChops, ImageStat


PANEL = (1920, 1080)


def marker(image, height):
    # The eight luma cells in n3/vectors.py are big-endian. Sample centres
    # only: C2D and the reference scaler can round the edges differently.
    index = 0
    for bit in range(8):
        x = (80 + 32 * bit) * 1080 // height
        rgb = image.getpixel((x, 144 * 1080 // height))
        if max(rgb) > 32 and min(rgb) < 223:
            raise ValueError(f'not a binary marker at bit {bit}: {rgb}')
        index = 2 * index + (min(rgb) >= 223)
    if index >= 120:
        raise ValueError(f'frame number {index} out of range')
    return index


def reference(stream, codec, frame):
    # Each GOP contains its own headers. Decode from the preceding IDR, not
    # a cached image and not a seek into an arbitrary byte offset.
    gop = bytearray()
    for i in range(frame + 1):
        size, idr, crc = struct.unpack('<3I', stream.read(12))
        if not 6 <= size <= 1 << 20 or idr != (i % 30 == 0):
            raise ValueError(f'invalid record {i}')
        au = stream.read(size)
        if len(au) != size or zlib.crc32(au) != crc:
            raise ValueError(f'corrupt access unit {i}')
        if i >= frame - frame % 30:
            gop.extend(au)
    filters = (f'select=eq(n\\,{frame % 30}),'
               'scale=1920:1080:in_color_matrix=bt709:in_range=tv:flags=bilinear')
    pixels = subprocess.check_output([
        'ffmpeg', '-v', 'error', '-xerror', '-f', ('h264', 'hevc')[codec],
        '-i', 'pipe:0', '-vf', filters, '-frames:v', '1', '-pix_fmt', 'rgb24',
        '-f', 'rawvideo', 'pipe:1'], input=gop, timeout=10)
    return Image.frombytes('RGB', PANEL, pixels)


def check(clip, panel):
    with Image.open(panel) as source:
        if source.size != PANEL:
            raise ValueError(f'expected native 1920x1080 capture, got {source.size}')
        image = source.convert('RGB')
    with clip.open('rb') as stream:
        magic, codec, w, h, fps, count = struct.unpack('<4s5I', stream.read(24))
        if ((magic, fps, count) != (b'AVT1', 60, 120) or codec not in (0, 1)
                or (w, h) not in ((1280, 720), PANEL)):
            raise ValueError('not an N3 diagnostic AVT1 clip')
        frame = marker(image, h)
        expected = reference(stream, codec, frame)
    # The VOP and libswscale reconstruct 4:2:0 chroma differently at edges.
    # Check shapes at full luma resolution and colour on 8x8 block averages.
    # Keep raw channel errors in the output: this is not a colour calibration.
    def mae(a, b):
        return max(ImageStat.Stat(ImageChops.difference(a, b)).mean)

    def luma(rgb):
        return rgb.convert('L', (0.2126, 0.7152, 0.0722, 0))

    regions = {
        'label': (64, 46, 500, 94),
        'digits': (w - 177, 108, w - 60, 180),
        'timecode': (w - 760, 108, w - 360, 180),
        'scene': (0, 192, w, h),
    }
    errors = {}
    for name, box in regions.items():
        rect = tuple(v * 1080 // h for v in box)
        a, b = image.crop(rect), expected.crop(rect)
        shape = mae(luma(a), luma(b))
        colour = mae(a.reduce(8), b.reduce(8))
        raw = mae(a, b)
        errors[name] = [round(v, 2) for v in (shape, colour, raw)]
        if shape > 8 or colour > 10 or (name == 'scene' and raw > 5):
            raise ValueError(f'{name} mismatch (luma, block RGB, raw RGB): {errors[name]}')
    print(f'PASS {clip.name} frame={frame} {w}x{h} -> 1920x1080 '
          f'MAE (luma, block RGB, raw RGB): {errors}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clip', type=Path)
    parser.add_argument('panel', type=Path)
    args = parser.parse_args()
    try:
        check(args.clip, args.panel)
    except (ValueError, struct.error) as error:
        parser.error(str(error))
