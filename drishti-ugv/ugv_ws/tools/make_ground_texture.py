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
                   "src", "drishti_sim", "worlds", "ground.png")


def chunk(kind, data):
    return (struct.pack(">I", len(data)) + kind + data
            + struct.pack(">I", zlib.crc32(kind + data)))


rng = np.random.default_rng(0)
image = np.zeros((SIZE, SIZE))
for cell in (1, 4, 16, 64):
    image += np.kron(rng.random((SIZE // cell, SIZE // cell)), np.ones((cell, cell)))
image = (image - image.min()) / (image.max() - image.min())
grey = (95 + 10 * np.round(16 * image)).astype(np.uint8)
rows = np.repeat(grey[:, :, None], 3, axis=2).reshape(SIZE, -1)
raw = np.hstack([np.zeros((SIZE, 1), np.uint8), rows]).tobytes()
with open(OUT, "wb") as fh:
    fh.write(b"\x89PNG\r\n\x1a\n"
             + chunk(b"IHDR", struct.pack(">IIBBBBB", SIZE, SIZE, 8, 2, 0, 0, 0))
             + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
