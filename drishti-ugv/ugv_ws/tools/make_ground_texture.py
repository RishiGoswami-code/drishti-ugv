#!/usr/bin/env python3
"""Regenerate drishti_sim/worlds/ground.png, the speckled ground of every world.

Speckle at several sizes, so there is something to track both near and far.
Same output every time.
"""
import os
import struct
import zlib

import numpy as np

SIZE = 2048
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   "src", "drishti_sim", "worlds")


def chunk(kind, data):
    return (struct.pack(">I", len(data)) + kind + data
            + struct.pack(">I", zlib.crc32(kind + data)))


def write(name, grey):
    size = grey.shape[0]
    rows = np.repeat(grey[:, :, None], 3, axis=2).reshape(size, -1)
    raw = np.hstack([np.zeros((size, 1), np.uint8), rows]).tobytes()
    with open(os.path.join(OUT, name), "wb") as fh:
        fh.write(b"\x89PNG\r\n\x1a\n"
                 + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0))
                 + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


rng = np.random.default_rng(0)
image = np.zeros((SIZE, SIZE))
for cell in (1, 4, 16, 64):
    image += np.kron(rng.random((SIZE // cell, SIZE // cell)), np.ones((cell, cell)))
image = (image - image.min()) / (image.max() - image.min())
grey = (95 + 10 * np.round(16 * image)).astype(np.uint8)
write("ground.png", grey)
# A texture is stretched over its whole surface. The ground plane is 120 m wide;
# platforms and ramps are 20 m or less, so they get a 20 m piece of it.
piece = round(SIZE * 20 / 120)
write("ground_20m.png", grey[:piece, :piece])
