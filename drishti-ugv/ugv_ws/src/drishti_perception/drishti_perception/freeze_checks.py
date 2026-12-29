# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Ways to notice that a live-looking camera has stopped telling the truth.

No ROS, numpy only. Every check gives a number per frame and no verdict, so all
of them can watch the same drive and their limits can be chosen afterwards.

  static   seconds the image has been byte-for-byte unchanged
  repeat   seconds every image has been a byte-for-byte copy of an earlier one
  diff     how much the image changed since the last one
  motion   does the image move the way the wheels say it should? 1 yes, 0 no

THE MOTION CHECK

Take a frame from a moment ago. Its depth and the wheel odometry say where each
visible point should be now. Where that differs from "nothing moved", the new
image votes for whichever of the two it is closer to. One rule serves colour
and depth alike.

Often there is nothing to vote on: driving straight over open flat ground, a
healthy depth image never changes. The check then says None, "cannot tell",
which is neither healthy nor frozen.
"""
from __future__ import annotations

import math
import zlib
from collections import OrderedDict
from typing import Optional, Tuple

import numpy as np

STRIDE = 4                  #: the checks work on a 160 x 120 image
MAX_RANGE_M = 12.0
#: How different "moved" and "nothing moved" must be for a pixel to vote.
MIN_CHANGE = {"rgb": 4.0, "depth": 0.05}
MIN_VOTES = 40
#: How far 1/depth may bend from one pixel to the next before it is an edge.
MAX_BEND = 0.06

Pose = Tuple[float, float, float]


def shrink_colour(image: np.ndarray) -> np.ndarray:
    """Grey image, averaged over blocks so that pixel noise mostly cancels."""
    grey = np.asarray(image, dtype=np.float32)
    if grey.ndim == 3:
        grey = grey.mean(axis=2)
    h, w = (n // STRIDE for n in grey.shape)
    return grey[:h * STRIDE, :w * STRIDE].reshape(
        h, STRIDE, w, STRIDE).mean(axis=(1, 3))


def shrink_depth(depth: np.ndarray) -> np.ndarray:
    """Sampled, not averaged: averaging invents surfaces at edges. 0 = none."""
    small = np.asarray(depth, dtype=np.float32)[
        STRIDE // 2::STRIDE, STRIDE // 2::STRIDE]
    return np.where(np.isfinite(small) & (small > 0.0)
                    & (small < MAX_RANGE_M), small, 0.0)


def shrink_intrinsics(k) -> Tuple[float, float, float, float]:
    """fx, fy, cx, cy for the small depth image."""
    fx, fy, cx, cy = k
    return (fx / STRIDE, fy / STRIDE,
            (cx - STRIDE // 2) / STRIDE, (cy - STRIDE // 2) / STRIDE)


#: The small depth image samples pixel 2 of every 4, the small colour image is
#: centred on 1.5. The same point is this much further along in colour.
COLOUR_SHIFT = (STRIDE // 2 - (STRIDE - 1) / 2) / STRIDE


def step(before: Pose, after: Pose) -> Pose:
    """`after` as seen from `before`: forward, left, turn."""
    dx, dy = after[0] - before[0], after[1] - before[1]
    c, s = math.cos(before[2]), math.sin(before[2])
    turn = after[2] - before[2]
    return (c * dx + s * dy, -s * dx + c * dy,
            math.atan2(math.sin(turn), math.cos(turn)))


def warp(depth: np.ndarray, k, moved: Pose, camera_xy: Tuple[float, float]):
    """Where each valid pixel of the old image should be now.

    Returns old pixel index, new column, new row and new distance, for the
    points still in view. `camera_xy` is the camera's place on the vehicle.
    """
    fx, fy, cx, cy = k
    h, w = depth.shape
    usable = depth > 0.0
    usable[-1], usable[:, -1] = False, False       # no neighbour to blend with
    index = np.flatnonzero(usable)
    v, u = np.divmod(index, w)
    z = depth.ravel()[index]
    # Optical x right, z forward; vehicle x forward, y left. Height is unchanged.
    ahead = z + camera_xy[0] - moved[0]
    left = -(u - cx) * z / fx + camera_xy[1] - moved[1]
    c, s = math.cos(moved[2]), math.sin(moved[2])
    z_new = c * ahead + s * left - camera_xy[0]
    left_new = -s * ahead + c * left - camera_xy[1]
    seen = z_new > 0.1
    index, z, z_new, left_new, v = (a[seen] for a in (index, z, z_new, left_new, v))
    u_new = cx - fx * left_new / z_new
    v_new = cy + (v - cy) * z / z_new
    inside = ((u_new >= 0) & (u_new <= w - 1.2)
              & (v_new >= 0) & (v_new <= h - 1.2))
    return index[inside], u_new[inside], v_new[inside], z_new[inside]


def sample(image: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Bilinear lookup."""
    u0, v0 = u.astype(int), v.astype(int)
    a, b = u - u0, v - v0
    return ((1 - b) * ((1 - a) * image[v0, u0] + a * image[v0, u0 + 1])
            + b * ((1 - a) * image[v0 + 1, u0] + a * image[v0 + 1, u0 + 1]))


def sample_depth(depth: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Depth between pixels; 0 where there is none or a surface ends.

    Interpolates 1/depth, which is exact on flat surfaces. Rounding to the
    nearest pixel is not harmless: far ground changes by metres per row, which
    looks like something moving.
    """
    u0, v0 = u.astype(int), v.astype(int)
    corners = np.stack([depth[v0 + j, u0 + i] for j in (0, 1) for i in (0, 1)])
    nearest, farthest = corners.min(axis=0), corners.max(axis=0)
    whole = (nearest > 0.0) & (farthest < 1.5 * nearest)
    inverse = np.divide(1.0, depth, out=np.zeros_like(depth), where=depth > 0.0)
    between = sample(inverse, u, v)
    return np.divide(1.0, between, out=np.zeros_like(between), where=whole)


def without_edges(depth: np.ndarray) -> np.ndarray:
    """Depth with the pixels at the end of a surface set to 0.

    1/depth is a straight line across any flat surface, so it only bends where
    one surface ends. Blending across such a place invents a surface: at the rim
    of a ditch that made a healthy camera look frozen.
    """
    inverse = np.divide(1.0, depth, out=np.zeros_like(depth), where=depth > 0.0)
    keep = depth > 0.0
    for line, kept in ((inverse, keep), (inverse.T, keep.T)):
        bend = np.abs(line[:-2] + line[2:] - 2.0 * line[1:-1])
        kept[1:-1] &= bend <= MAX_BEND * line[1:-1]
    return np.where(keep, depth, 0.0)


def motion_vote(kind: str, old: np.ndarray, new: np.ndarray,
                old_depth: np.ndarray, k, moved: Pose,
                camera_xy: Tuple[float, float]) -> Tuple[Optional[float], int]:
    """Share of the evidence that agrees with the wheels, and how many voted.

    `old` and `new` are small images of one stream, `old_depth` the depth that
    belongs to `old`. None when too few pixels could tell the difference.
    """
    if kind == "depth":
        old = old_depth = without_edges(old)
        new = without_edges(new)
    index, u, v, z = warp(old_depth, k, moved, camera_xy)
    if index.size < MIN_VOTES:
        return None, 0
    if kind == "depth":
        still, now = sample_depth(old, u, v), sample_depth(new, u, v)
        # Only surfaces that come nearer. One that should move away may simply
        # be hidden behind something closer, which proves nothing.
        expected = z - still
        usable = (still > 0.0) & (now > 0.0) & (expected < -MIN_CHANGE[kind])
    else:
        v_old, u_old = np.divmod(index, old.shape[1])
        d = COLOUR_SHIFT
        still, now = sample(old, u + d, v + d), sample(new, u + d, v + d)
        expected = sample(old, u_old + d, v_old + d) - still
        usable = np.abs(expected) > MIN_CHANGE[kind]
    votes = int(np.count_nonzero(usable))
    if votes < MIN_VOTES:
        return None, votes
    expected, seen = expected[usable], (now - still)[usable]
    weight = np.minimum(np.abs(expected), 5.0 * MIN_CHANGE[kind])
    agrees = np.abs(seen - expected) < np.abs(seen)
    return float(weight[agrees].sum() / weight.sum()), votes


class RepeatTracker:
    """`static` and `repeat` for one stream."""

    def __init__(self, memory_s: float = 10.0) -> None:
        self.memory_s = memory_s
        self.seen: "OrderedDict[int, float]" = OrderedDict()
        self.last = None
        self.changed_at = 0.0
        self.new_at = 0.0

    def update(self, data, stamp: float) -> Tuple[float, float]:
        code = zlib.crc32(data)
        if code != self.last:
            self.changed_at = stamp
        if code not in self.seen:
            self.new_at = stamp
        self.last = code
        self.seen[code] = stamp
        self.seen.move_to_end(code)
        while next(iter(self.seen.values())) < stamp - self.memory_s:
            self.seen.popitem(last=False)
        return stamp - self.changed_at, stamp - self.new_at


def change(old: Optional[np.ndarray], new: np.ndarray) -> Optional[float]:
    """Mean absolute change between small images, over pixels valid in both."""
    if old is None or old.shape != new.shape:
        return None
    both = (old > 0.0) & (new > 0.0)
    return float(np.abs(new - old)[both].mean()) if both.any() else None
