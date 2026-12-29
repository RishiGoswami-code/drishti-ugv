# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Apply a mission's sampled light and ground friction to its world file.

Camera noise is a launch argument (camera_noise) because it belongs to the
robot. Depth dropout is sampled but NOT applied: nothing here simulates it.
"""
from __future__ import annotations

import math
import os
import re
import shutil

from .scenarios import Randomisation

DRIVEN_ON = ("ground_plane", "platform", "ditch_bridge", "ramp", "steep_ramp")


def _set(text: str, pattern: str, value: str) -> str:
    out, n = re.subn(pattern, lambda m: m.group(1) + value + m.group(2),
                     text, count=1, flags=re.S)
    if n != 1:
        raise ValueError("world file has nothing matching %r" % pattern)
    return out


def world_text(text: str, r: Randomisation) -> str:
    """The same world under another sun and on other ground."""
    az, el = math.radians(r.sun_azimuth_deg), math.radians(r.sun_elevation_deg)
    # Light travels from the sun to the ground.
    sun = "%.4f %.4f %.4f" % (-math.cos(el) * math.cos(az),
                              -math.cos(el) * math.sin(az), -math.sin(el))
    text = _set(text, r'(<scene>.*?<ambient>).*?(</ambient>)',
                "%.3f %.3f %.3f 1" % ((r.ambient,) * 3))
    text = _set(text, r'(name="sun">.*?<direction>).*?(</direction>)', sun)
    # Everything that is driven on, not only the plane under it.
    for name in re.findall(r'<model name="(\w+)">', text):
        if name.startswith(DRIVEN_ON):
            for mu in ("mu", "mu2"):
                text = _set(text, r'(<model name="%s">.*?<%s>).*?(</%s>)'
                            % (name, mu, mu), "%.3f" % r.ground_friction)
    return text


def write_world(source: str, target: str, r: Randomisation) -> None:
    """Write the changed world, with the textures it refers to beside it."""
    folder = os.path.dirname(os.path.abspath(target))
    os.makedirs(folder, exist_ok=True)
    with open(source, encoding="utf-8") as fh:
        text = world_text(fh.read(), r)
    with open(target, "w", encoding="utf-8") as fh:
        fh.write(text)
    for name in set(re.findall(r"<albedo_map>(.*?)</albedo_map>", text)):
        shutil.copy(os.path.join(os.path.dirname(source), name), folder)
