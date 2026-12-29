#!/usr/bin/env python3
"""The mod's look as files the goggles read without a font or picture library: assets/*.rgba ("NC02", width, height, then runs of equal pixels: count, RGBA) and assets/*.tgf (the fonts of tinkerglass's
UI library, its gen_font.py's format). Run after a change; the outputs are kept with the sources:   python brand/gen_brand.py TINKERGLASS_DIR        Needs Pillow.

The logo: ../../branding of the project (guidelines.md there). The font: Quicksand Bold (SIL OFL 1.1, Quicksand-OFL.txt), the logotype's own, in the places of Atkinson Hyperlegible:
same sizes, same height of a line, its letters set on the same base line, so that nothing in the menu moves. The log keeps Atkinson Hyperlegible Mono.
SPDX-License-Identifier: AGPL-3.0-or-later"""
import shutil, struct, sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

here = Path(__file__).resolve().parent; out = here.parent / "assets"; tg = Path(sys.argv[1]) / "device/lib/ui/font"

def picture(src, name, w, canvas=None):
    im = Image.open(here / src).convert("RGBA"); im = im.crop(im.getchannel("A").getbbox())
    im = im.convert("RGBa").resize((w, round(im.height * w / im.width)), Image.LANCZOS).convert("RGBA")   # premultiplied, so that no edge takes the colour of what is transparent
    if canvas:
        c = Image.new("RGBA", canvas, (0, 0, 0, 0)); c.paste(im, ((canvas[0] - im.width) // 2, (canvas[1] - im.height) // 2)); im = c
    b = im.tobytes(); px = [b[i:i + 4] if b[i + 3] else b"\0\0\0\0" for i in range(0, len(b), 4)]; o = bytearray(); i = 0
    while i < len(px):
        n = 1
        while n < 255 and i + n < len(px) and px[i + n] == px[i]: n += 1
        o += bytes([n]) + px[i]; i += n
    (out / name).write_bytes(b"NC02" + struct.pack("<II", *im.size) + bytes(o)); print(name, im.size, len(o))

picture("open-avatar-symbol-1024.png", "logo_tile.rgba", 136, (200, 120))      # Select Aircraft: DuStatusMenuUavSwitchIndexedImageMenuItem's picture
picture("open-avatar-logotype-dark.png", "logo_type.rgba", 800)                # the start
picture("open-avatar-logotype-dark.png", "logo_type_small.rgba", 320)          # Device Info

CHARS = [chr(c) for c in range(32, 127)] + list("·…–—‹›°×")
def font(name, like, px):
    f = ImageFont.truetype(str(here / "Quicksand.ttf"), px); f.set_variation_by_name(b"Bold")
    a = ImageFont.truetype(str(tg / like), px); asc, desc = a.getmetrics(); shift = asc - f.getmetrics()[0]
    table, data = [], bytearray()
    for ch in CHARS:
        x0, y0, x1, y1 = f.getbbox(ch); w, h = max(0, x1 - x0), max(0, y1 - y0)
        table.append((ord(ch), w, h, x0, y0 + shift, round(f.getlength(ch)), len(data)))
        if w and h:
            im = Image.new("L", (w, h), 0); ImageDraw.Draw(im).text((-x0, -y0), ch, font=f, fill=255); data += im.tobytes()
    (out / name).write_bytes(b"TGF1" + struct.pack("<HHHHI", px, asc + desc + px // 6, asc, len(table), 0) + b"".join(struct.pack("<IHHhhHHI", c, w, h, x, y, adv, 0, o) for c, w, h, x, y, adv, o in table) + bytes(data))
    print(name, px, len(data))
font("body.tgf", "AtkinsonHyperlegible-Regular.ttf", 34); font("strong.tgf", "AtkinsonHyperlegible-Bold.ttf", 34)
font("small.tgf", "AtkinsonHyperlegible-Regular.ttf", 26); font("title.tgf", "AtkinsonHyperlegible-Bold.ttf", 52)
shutil.copyfile(tg / "mono.tgf", out / "mono.tgf")
