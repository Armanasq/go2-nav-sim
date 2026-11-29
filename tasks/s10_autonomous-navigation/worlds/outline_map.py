#!/usr/bin/env python3
"""A map with only the outline of each obstacle occupied, the inside unknown, as slam_toolbox would draw it (it never sees
the inside of a wall or a block).   usage: python3 worlds/outline_map.py corner      -> worlds/corner_outline.{pgm,yaml}
make_worlds.py fills every obstacle. AMCL's likelihood field scores a beam end by its distance to the nearest occupied cell,
so inside a filled block every beam end scores as a hit: a pose inside the block can match a scan about as well as the true
pose (10.06, Failure analysis). Here occupied cells further than `keep` cells from any free cell become unknown (205)."""
import pathlib, sys

import numpy as np
from scipy import ndimage

HERE = pathlib.Path(__file__).resolve().parent


def outline(img, keep=2):
    occ, free = img < 50, img > 250
    near_free = ndimage.binary_dilation(free, np.ones((3, 3), bool), iterations=keep)
    out = img.copy()
    out[occ & ~near_free] = 205
    return out


if __name__ == '__main__':
    name = sys.argv[1]
    raw = (HERE / f'{name}.pgm').read_bytes()
    magic, w, h, maxval, data = raw.split(maxsplit=4)
    img = np.frombuffer(data, np.uint8)[:int(w) * int(h)].reshape(int(h), int(w))
    out = outline(img)
    (HERE / f'{name}_outline.pgm').write_bytes(f'P5\n{w.decode()} {h.decode()}\n255\n'.encode() + out.tobytes())
    meta = (HERE / f'{name}.yaml').read_text().replace(f'image: {name}.pgm', f'image: {name}_outline.pgm')
    (HERE / f'{name}_outline.yaml').write_text(meta)
    print(f'{name}_outline: {(img < 50).sum()} occupied cells -> {(out < 50).sum()}, {(out == 205).sum() - (img == 205).sum()} made unknown')
