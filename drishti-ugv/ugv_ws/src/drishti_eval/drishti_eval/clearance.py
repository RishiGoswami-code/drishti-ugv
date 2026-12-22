# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""How close the vehicle came to the obstacles in a world. No ROS.

Computed from the ground-truth track and the world file, not from a contact
sensor. That gives a distance for every run instead of a yes or no, and it can
be recomputed from the bag later.

Only upright obstacles count (OBSTACLES). Ramps, humps and platforms are there
to be driven on.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

OBSTACLES = ("rock", "tree", "corridor_wall")

#: Hull length, and width over the wheels, from drishti.urdf.xacro.
HALF_LENGTH = 0.30
HALF_WIDTH = 0.25
#: Top of the hull above the ground.
VEHICLE_TOP = 0.25
#: Solid bodies stop each other at the surface, so contact is "almost zero".
CONTACT_M = 0.02


@dataclass(frozen=True)
class Obstacle:
    name: str
    x: float
    y: float
    yaw: float
    radius: float = 0.0                      # round when > 0, else a box
    half: Tuple[float, float] = (0.0, 0.0)


def _pose(element) -> Tuple[float, ...]:
    text = element.findtext("pose") if element is not None else None
    return tuple(float(v) for v in text.split()) if text else (0.0,) * 6


def _compose(a, b):
    """Planar composition; upright obstacles only ever turn about z."""
    c, s = math.cos(a[5]), math.sin(a[5])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            a[2] + b[2], 0.0, 0.0, a[5] + b[5])


def obstacles(sdf_text: str, ground: float = 0.0) -> List[Obstacle]:
    """Upright obstacles beside a vehicle driving at height `ground`."""
    out = []
    for model in ET.fromstring(sdf_text).find("world").findall("model"):
        name = model.get("name", "")
        if not name.startswith(OBSTACLES):
            continue
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                x, y, z, _, _, yaw = _compose(
                    _compose(_pose(model), _pose(link)), _pose(collision))
                z -= ground
                geometry = collision.find("geometry")
                sphere = geometry.findtext("sphere/radius")
                cylinder = geometry.findtext("cylinder/radius")
                box = geometry.findtext("box/size")
                if sphere:
                    # Its width at the height nearest its centre that the
                    # vehicle can reach.
                    r = float(sphere)
                    off = z - min(max(z, 0.0), VEHICLE_TOP)
                    if abs(off) < r:
                        out.append(Obstacle(name, x, y, yaw,
                                            math.sqrt(r * r - off * off)))
                elif cylinder:
                    if z - float(geometry.findtext("cylinder/length")) / 2.0 < VEHICLE_TOP:
                        out.append(Obstacle(name, x, y, yaw, float(cylinder)))
                elif box:
                    sx, sy, sz = (float(v) for v in box.split())
                    if z - sz / 2.0 < VEHICLE_TOP:
                        out.append(Obstacle(name, x, y, yaw, 0.0, (sx / 2, sy / 2)))
                else:
                    raise ValueError("%s: unsupported obstacle shape" % name)
    return out


def _to_box(px, py, x, y, yaw, half) -> float:
    """Distance from a point to a rectangle; 0 inside."""
    dx, dy = px - x, py - y
    c, s = math.cos(yaw), math.sin(yaw)
    return math.hypot(max(abs(c * dx + s * dy) - half[0], 0.0),
                      max(abs(-s * dx + c * dy) - half[1], 0.0))


def _outline(x, y, yaw, half, step=0.05):
    c, s = math.cos(yaw), math.sin(yaw)
    nx, ny = (max(1, math.ceil(2 * h / step)) for h in half)
    edge = [(-half[0] + 2 * half[0] * i / nx, sy * half[1])
            for i in range(nx + 1) for sy in (-1, 1)]
    edge += [(sx * half[0], -half[1] + 2 * half[1] * i / ny)
             for i in range(ny + 1) for sx in (-1, 1)]
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in edge]


def clearance(pose: Tuple[float, float, float], o: Obstacle) -> float:
    """Gap between the vehicle at (x, y, yaw) and one obstacle; 0 on contact."""
    hull = (HALF_LENGTH, HALF_WIDTH)
    if o.radius > 0.0:
        return max(_to_box(o.x, o.y, *pose, hull) - o.radius, 0.0)
    return min(
        min(_to_box(px, py, o.x, o.y, o.yaw, o.half)
            for px, py in _outline(*pose, hull)),
        min(_to_box(px, py, *pose, hull)
            for px, py in _outline(o.x, o.y, o.yaw, o.half)))


def closest(track: Sequence[Tuple[float, float, float]],
            scenery: Sequence[Obstacle]) -> Tuple[Optional[float], Optional[str]]:
    """(smallest gap over the run, which obstacle); (None, None) without any."""
    best = min(((clearance(p, o), o.name) for p in track for o in scenery),
               default=(None, None))
    return best
