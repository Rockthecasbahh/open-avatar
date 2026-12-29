#!/usr/bin/env python3
"""Pictures of the menu (test/menu_render.c) on a stand-in for the live picture:  screens.py build/test/screens OUT.png NAME [NAME...]    four on a sheet, one alone in full size.   SPDX-License-Identifier: AGPL-3.0-or-later"""
import sys, numpy as np
from PIL import Image
src, out, names = sys.argv[1], sys.argv[2], sys.argv[3:]
def load(n):
    a = np.fromfile(f'{src}/{n}.bgra', np.uint8).reshape(1080, 1920, 4).astype(float); al = a[..., 3:] / 255
    y = np.linspace(0, 1, 1080)[:, None]; bg = np.zeros((1080, 1920, 3)); sky = y < .45
    bg[...] = np.where(sky[..., None], np.stack([150 + 60 * y, 185 + 40 * y, 225 + 0 * y], -1), np.stack([70 + 50 * y, 110 + 20 * y, 55 + 10 * y], -1))
    return Image.fromarray(np.clip(a[..., 2::-1] * al + bg * (1 - al), 0, 255).astype(np.uint8))
if len(names) == 1: load(names[0]).save(out)
else:
    s = Image.new('RGB', (1920, 540 * ((len(names) + 1) // 2)))
    for i, n in enumerate(names): s.paste(load(n).resize((960, 540), Image.LANCZOS), ((i % 2) * 960, (i // 2) * 540))
    s.save(out)
