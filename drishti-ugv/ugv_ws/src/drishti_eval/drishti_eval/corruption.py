# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""What a faulty camera sends instead of the truth. No ROS, numpy only.

A freeze that repeats exact bytes is caught by comparing exact bytes, which
makes testing one with the other circular. These are the two harder cases:

  noisy freeze   the picture is stuck, but noise added after it still changes
  loop           a short stretch of old frames plays again and again
"""
from __future__ import annotations

from collections import deque
from typing import Deque, Optional, Tuple

import numpy as np

#: Noise added to a stuck frame: 8-bit levels, and metres. The same size as the
#: simulated sensors' own noise, so its strength does not give the fault away.
RGB_NOISE = 1.3
DEPTH_NOISE_M = 0.005


def with_noise(data: bytes, encoding: str, rng: np.random.Generator) -> bytes:
    """The same image with fresh sensor noise on it."""
    if encoding == "32FC1":
        depth = np.frombuffer(data, dtype=np.float32)
        # inf and NaN (nothing measured) stay what they are.
        return (depth + rng.normal(0.0, DEPTH_NOISE_M, depth.size)
                .astype(np.float32)).tobytes()
    if encoding in ("rgb8", "bgr8", "mono8"):
        pixels = np.frombuffer(data, dtype=np.uint8)
        noise = rng.standard_normal(pixels.size, dtype=np.float32) * RGB_NOISE
        return np.clip(np.rint(pixels + noise), 0, 255).astype(np.uint8).tobytes()
    raise ValueError("no noise model for image encoding %r" % encoding)


class History:
    """The last few seconds of a stream, to replay as a loop.

    Frames are chosen by time, not by counting, so two cameras looped together
    stay in step even if one of them lost a frame.
    """

    def __init__(self, length_s: float) -> None:
        if not length_s > 0.0:
            raise ValueError("loop length must be positive, got %r" % length_s)
        self.length_s = length_s
        self.frames: Deque[Tuple[float, object]] = deque()

    def add(self, stamp: float, frame) -> None:
        self.frames.append((stamp, frame))
        while self.frames[0][0] < stamp - self.length_s - 0.1:
            self.frames.popleft()

    def replay(self, stamp: float, onset: float) -> Optional[object]:
        """The old frame to show at `stamp`, for a loop that began at `onset`."""
        if not self.frames:
            return None
        wanted = onset - self.length_s + (stamp - onset) % self.length_s
        return min(self.frames, key=lambda f: abs(f[0] - wanted))[1]
