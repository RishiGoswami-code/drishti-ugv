# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Recent wheel odometry, looked up at the exact time of a camera frame."""
from __future__ import annotations

import math
from collections import deque
from typing import Optional, Tuple


class PoseTrack:

    def __init__(self, memory_s: float) -> None:
        self.memory_s = memory_s
        self.poses = deque()                       # (t, x, y, yaw, v, w)

    @property
    def latest(self) -> float:
        return self.poses[-1][0] if self.poses else -math.inf

    def add(self, t: float, x: float, y: float, qz: float, qw: float,
            v: float, w: float) -> None:
        if t <= self.latest:
            return
        yaw = 2.0 * math.atan2(qz, qw)
        if self.poses:                             # keep the angle continuous
            last = self.poses[-1][3]
            yaw = last + math.remainder(yaw - last, 2.0 * math.pi)
        self.poses.append((t, x, y, yaw, v, w))
        while self.poses[0][0] < t - self.memory_s:
            self.poses.popleft()

    def at(self, t: float) -> Optional[Tuple[float, float, float, float, float]]:
        """x, y, yaw, v, w at time t. None if odometry does not cover it."""
        after = None
        for pose in reversed(self.poses):
            if pose[0] <= t:
                if after is None:
                    return pose[1:] if pose[0] == t else None
                if after[0] - pose[0] > 0.5:
                    return None
                f = (t - pose[0]) / (after[0] - pose[0])
                return tuple(a + f * (b - a) for a, b in zip(pose[1:], after[1:]))
            after = pose
        return None
