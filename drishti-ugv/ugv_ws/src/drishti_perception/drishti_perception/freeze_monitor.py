# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Pairs each camera frame with odometry and an earlier frame, and scores it.

No ROS: the node feeds it live topics, the tests a synthetic scene, and
recorded drives can be fed the same way.
"""
from __future__ import annotations

import math
from collections import deque
from typing import List

import numpy as np

from . import freeze_checks as F
from .pose_track import PoseTrack


class FreezeMonitor:

    def __init__(self, camera_xy=(0.28, 0.06), min_travel: float = 0.10,
                 min_turn: float = 0.06, memory_s: float = 2.0) -> None:
        self.camera_xy = camera_xy      #: left camera on the vehicle
        self.min_travel = min_travel    #: compare with a frame this far back
        self.min_turn = min_turn
        self.memory_s = memory_s
        self.k = None                   #: intrinsics of the shrunken image
        self.track = PoseTrack(memory_s + 1.0)
        self.repeats = {"rgb": F.RepeatTracker(), "depth": F.RepeatTracker()}
        self.frames = {"rgb": deque(), "depth": deque()}      # (stamp, small)
        self.waiting = deque()

    def add_pose(self, t, x, y, qz, qw, v, w) -> List[dict]:
        """Returns the scores of the frames odometry has now caught up with.

        The extra 0.05 s gives the other stream its chance to arrive.
        """
        self.track.add(t, x, y, qz, qw, v, w)
        done = []
        while self.waiting and self.waiting[0][1] <= self.track.latest - 0.05:
            done.append(self.score(*self.waiting.popleft()))
        return done

    def add_image(self, kind: str, stamp: float, image: np.ndarray) -> None:
        """`image`: grey or colour levels, or depth in metres."""
        static, repeat = self.repeats[kind].update(
            np.ascontiguousarray(image), stamp)
        small = (F.shrink_colour if kind == "rgb" else F.shrink_depth)(image)
        frames = self.frames[kind]
        row = {"s": kind, "t": round(stamp, 4),
               "static": round(static, 4), "repeat": round(repeat, 4),
               "diff": F.change(frames[-1][1] if frames else None, small)}
        frames.append((stamp, small))
        while frames[0][0] < stamp - self.memory_s:
            frames.popleft()
        self.waiting.append((kind, stamp, small, row))

    def score(self, kind: str, stamp: float, small, row: dict) -> dict:
        here = self.track.at(stamp)
        row.update(motion=None, votes=0, v=None, w=None)
        if here is not None:
            row.update(v=round(here[3], 4), w=round(here[4], 4))
            reference = self.reference(kind, stamp, here)
            if reference is not None and self.k is not None:
                old, old_depth, moved = reference
                row["motion"], row["votes"] = F.motion_vote(
                    kind, old, small, old_depth, self.k, moved, self.camera_xy)
        return row

    def reference(self, kind: str, stamp: float, here):
        """The newest earlier frame, with its depth, that is far enough back."""
        for then, old in reversed(self.frames[kind]):
            if then >= stamp:
                continue
            before = self.track.at(then)
            if before is None:
                return None
            moved = F.step(before[:3], here[:3])
            if (math.hypot(moved[0], moved[1]) < self.min_travel
                    and abs(moved[2]) < self.min_turn):
                continue
            for t, depth in self.frames["depth"]:
                if abs(t - then) < 0.005:
                    return old, depth, moved
        return None
