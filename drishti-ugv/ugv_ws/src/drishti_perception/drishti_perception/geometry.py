# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Points and obstacle distance straight from the depth image. No ROS, numpy only.

A detector names things; it does not guarantee to see them. A rock is not in
the label set of a stock detector, so the emergency distance must not depend on
one. This measures whatever stands in the vehicle's path, named or not.

Coordinates are the ROS optical frame: x right, y down, z forward.
"""
from __future__ import annotations

import math

import numpy as np


def valid_fraction(depth: np.ndarray, stride: int = 4) -> float:
    """Share of sampled pixels carrying a finite, positive depth."""
    sample = np.asarray(depth)[::stride, ::stride]
    if sample.size == 0:
        return 0.0
    return float(np.count_nonzero(np.isfinite(sample) & (sample > 0.0))
                 / sample.size)


def unproject(depth: np.ndarray, fx: float, fy: float, cx: float, cy: float,
              stride: int = 4) -> np.ndarray:
    """Every stride-th valid pixel as an (N, 3) float32 array of points."""
    if depth.ndim != 2:
        raise ValueError("depth must be a 2-D array, got shape %r" % (depth.shape,))
    if not (fx > 0.0 and fy > 0.0):
        raise ValueError("camera is not calibrated: fx=%r fy=%r" % (fx, fy))
    z = np.asarray(depth[::stride, ::stride], dtype=np.float32)
    v, u = np.nonzero(np.isfinite(z) & (z > 0.0))
    d = z[v, u]
    return np.column_stack((
        (u * stride - cx) * d / fx,
        (v * stride - cy) * d / fy,
        d)).astype(np.float32)


def nearest_in_path(points: np.ndarray, camera_height: float,
                    half_width: float, min_height: float, max_height: float,
                    min_points: int = 12) -> float:
    """Forward distance to the nearest thing standing in the vehicle's path.

    The path is the corridor straight ahead, `half_width` to each side, between
    `min_height` and `max_height` above flat ground. The `min_points`-th
    nearest point is used, not the nearest, so a few bad pixels cannot stop the
    vehicle. NaN means nothing was found.
    """
    if points.size == 0:
        return float("nan")
    height = camera_height - points[:, 1]
    ahead = points[(np.abs(points[:, 0]) <= half_width)
                   & (height >= min_height) & (height <= max_height), 2]
    if ahead.size < min_points:
        return float("nan")
    return float(np.partition(ahead, min_points - 1)[min_points - 1])


def closer(a: float, b: float) -> float:
    """The smaller finite distance; NaN only when neither is finite."""
    finite = [d for d in (a, b) if math.isfinite(d)]
    return min(finite) if finite else float("nan")
