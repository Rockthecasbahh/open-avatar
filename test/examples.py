#!/usr/bin/env python3
"""The README's pictures: test/examples.c's screens and an example of Betaflight's OSD over photos that stand in for the camera.
    examples.py SCREENS_DIR TINKERGLASS_DIR PHOTO_1 PHOTO_2 PHOTO_3 OUT_DIR       -> flight.jpg (one screen), menus.jpg (four)
The OSD's glyphs are Betaflight's own (GPL-3.0), as tinkerglass's mod osd_fonts carries them.   SPDX-License-Identifier: AGPL-3.0-or-later"""
import os, struct, sys
from PIL import Image, ImageFilter
src, tg, photos, out = sys.argv[1], sys.argv[2], sys.argv[3:6], sys.argv[6]
W, H, CW, CH, X0 = 1920, 1080, 36, 54, 6                       # the goggles' HD canvas: 53 x 20 cells of 36 x 54
sys.path.insert(0, os.path.join(tg, 'mods', 'osd_fonts'))
from gen_dpf import lzw_decode

def sheet(name):
    d = open(os.path.join(tg, 'mods', 'osd_fonts', 'assets', name), 'rb').read()
    for i in range(struct.unpack_from('<H', d, 6)[0]):
        at = 8 + 64 * i
        if d[at:at + 32].rstrip(b'\0') == b'MxDisplayPortBFHDFont':
            _, _, w, h, _, _, off = struct.unpack_from('<HHHHHHI', d, at + 32)
            return Image.frombytes('RGBA', (w, h), lzw_decode(d[off:], w * h * 4)).getchannel('A')
def photo(path):
    p = Image.open(path).convert('RGB'); w, h = p.size; k = max(W / w, H / h)
    p = p.resize((round(w * k), round(h * k)), Image.LANCZOS); x, y = (p.width - W) // 2, (p.height - H) // 2
    return p.crop((x, y, x + W, y + H))
def menu(name): return Image.frombytes('RGBA', (W, H), open(f'{src}/{name}.bgra', 'rb').read(), 'raw', 'BGRA')

text, icons = sheet('text-betaflight.dpf'), sheet('icons-betaflight.dpf')
def osd():
    """what a pilot has on it: link, satellites, way home, horizon, speed, height, battery, current, time"""
    ink = Image.new('L', (W, H), 0)
    def put(col, row, *what):
        for w in what:
            for c in (w.encode() if isinstance(w, str) else [w]):
                s, k = (text, c - 0x20) if 0x20 <= c < 0x60 else (icons, c)     # (the text layer begins at the space)
                g = s.crop(((k & 15) * CW, (k >> 4) * CH, (k & 15) * CW + CW, (k >> 4) * CH + CH)); ink.paste(g, (X0 + col * CW, row * CH)); col += 1
    put(2, 1, 0x01, '99'); put(46, 1, 0x1E, 0x1F, '18'); put(23, 1, 0x11, '184', 0x0C, ' ', 0x68)
    for r in range(6, 13): put(18, r, 0x13); put(34, r, 0x13)
    put(19, 9, 0x03); put(33, 9, 0x02)
    for k in range(9):                                         # the horizon, tilted a little: nine heights a cell
        y = 9 * CH + 26 + (k - 4) * -7; put(22 + k, y // CH, 0x80 + (y % CH) // 6) if k not in (3, 4, 5) else None
    put(25, 9, 0x72, 0x73, 0x74); put(9, 9, '67', 0x9E); put(40, 9, 0x7F, '38.2', 0x0C)
    put(2, 16, 0x92, '3.91', 0x06); put(2, 17, 0x97, '15.6', 0x06); put(45, 16, '12.4', 0x9A); put(45, 17, ' 482', 0x07); put(24, 16, 'ACRO'); put(23, 17, 0x9C, '02:47')
    edge = ink.filter(ImageFilter.MaxFilter(5)).filter(ImageFilter.GaussianBlur(1)); o = Image.new('RGBA', (W, H), (0, 0, 0, 0)); o.putalpha(edge.point(lambda v: v * 7 // 10))
    o.alpha_composite(Image.merge('RGBA', [Image.new('L', (W, H), 240)] * 3 + [ink])); return o
def screen(path, name, with_osd):
    p = photo(path).convert('RGBA')
    if with_osd: p.alpha_composite(osd())
    p.alpha_composite(menu(name)); return p.convert('RGB')

os.makedirs(out, exist_ok=True)
screen(photos[0], 'flight', True).resize((1280, 720), Image.LANCZOS).save(f'{out}/flight.jpg', quality=80, optimize=True, progressive=True)
four = Image.new('RGB', (1920 + 16, 1080 + 16), (255, 255, 255))
for i, (n, p) in enumerate((('quick', 1), ('channel', 1), ('settings', 2), ('camera', 2))): four.paste(screen(photos[p], n, False).resize((960, 540), Image.LANCZOS), ((i % 2) * 976, (i // 2) * 556))
four.save(f'{out}/menus.jpg', quality=80, optimize=True, progressive=True)
print(*(f'{f}: {os.path.getsize(os.path.join(out, f)) // 1024} KB' for f in ('flight.jpg', 'menus.jpg')))
