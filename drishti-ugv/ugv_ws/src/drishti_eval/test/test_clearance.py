# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Tests for the obstacle clearance that decides whether a run had a collision.

    python test/test_clearance.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from drishti_eval.clearance import (  # noqa: E402
    CONTACT_M, Obstacle, clearance, closest, obstacles)
from drishti_eval.scenarios import ground_height, suite  # noqa: E402

WORLDS = os.path.join(HERE, "..", "..", "drishti_sim", "worlds")
_checks = 0
_failures = 0


def CHECK(cond, note):
    global _checks, _failures
    _checks += 1
    if not cond:
        _failures += 1
        print("  FAIL  " + note)


def CLOSE(a, b, note, tol=1e-9):
    CHECK(abs(a - b) <= tol, "%s: got %r, want %r" % (note, a, b))


def load(world):
    with open(os.path.join(WORLDS, world), encoding="utf-8") as fh:
        return obstacles(fh.read(), ground_height(world))


def test_round():
    rock = Obstacle("rock", 2.0, 0.0, 0.0, radius=0.5)
    CLOSE(clearance((0, 0, 0), rock), 2.0 - 0.3 - 0.5, "nose to rock")
    CLOSE(clearance((0, 0, math.pi / 2), rock), 2.0 - 0.25 - 0.5, "side to rock")
    CLOSE(clearance((1.9, 0, 0), rock), 0.0, "overlapping")


def test_box():
    wall = Obstacle("corridor_wall", 2.0, 0.0, 0.0, half=(0.1, 5.0))
    CLOSE(clearance((0, 0, 0), wall), 1.6, "nose to wall")
    CLOSE(clearance((2.0, 0, 0), wall), 0.0, "straddling a thin wall")
    turned = Obstacle("rock", 2.0, 0.0, math.pi / 2, half=(5.0, 0.1))
    CLOSE(clearance((0, 0, 0), turned), 1.6, "the same wall, turned", 1e-6)


def test_easy_world():
    rocks = load("easy.sdf")
    CHECK([o.name for o in rocks] == ["rock_a", "rock_b", "rock_c"], "easy rocks")
    straight = [(0.05 * i, 0.0, 0.0) for i in range(161)]
    gap, name = closest(straight, rocks)
    CHECK(name == "rock_a", "nearest to the straight line is %s" % name)
    CLOSE(gap, 1.5 - 0.25 - 0.36, "gap on the straight line", 1e-3)
    CHECK(gap > CONTACT_M, "the straight line is free")
    CHECK(closest([(3.2, 1.2, 0.0)], rocks)[0] <= CONTACT_M, "driving into rock_a")


def test_other_worlds_parse():
    CHECK(len(load("medium.sdf")) == 4, "medium has four trees")
    CHECK(len(load("hard.sdf")) == 6, "hard has four rocks and two walls")
    CHECK(closest([], []) == (None, None), "nothing to hit")


def test_no_mission_starts_or_ends_in_a_rock():
    """Such a mission can only fail, and would be paid for."""
    rocks = load("easy.sdf")
    for m in suite(500, world="easy.sdf"):
        for pose in ((*m.start_xy, m.start_yaw), (*m.goal_xy, 0.0)):
            gap, name = closest([pose], rocks)
            CHECK(gap >= 0.85, "seed %d: %.2f m from %s" % (m.seed, gap, name))


def main():
    for name, test in sorted(globals().items()):
        if name.startswith("test_"):
            test()
    print("\n%d checks, %d failures" % (_checks, _failures))
    return 1 if _failures else 0


if __name__ == "__main__":
    sys.exit(main())
