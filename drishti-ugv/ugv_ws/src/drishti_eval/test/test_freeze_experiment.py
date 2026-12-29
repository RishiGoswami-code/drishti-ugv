# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Tests for the freeze experiment, from injected fault to scored drive.

A small ray caster draws textured ground and rocks for a moving camera. The
faults, the monitor and the scoring are the real ones. This shows that the
pieces work and what each check can see; it is no evidence about real cameras.

    python test/test_freeze_experiment.py
"""
import math
import os
import re
import sys
from xml.etree import ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(SRC, p) for p in ("drishti_eval", "drishti_perception")]

from drishti_eval.corruption import History, with_noise  # noqa: E402
from drishti_eval.faults import EXPERIMENT_STREAMS, FAILURE_SCENARIOS, LOOP_S  # noqa: E402
from drishti_eval.randomise import world_text  # noqa: E402
from drishti_eval.scenarios import WORLDS, generate  # noqa: E402
from drishti_eval.shadow import distance, judge  # noqa: E402
from drishti_perception import freeze_checks as F  # noqa: E402
from drishti_perception.freeze_monitor import FreezeMonitor  # noqa: E402

_checks = 0
_failures = 0


def CHECK(cond, note=""):
    global _checks, _failures
    _checks += 1
    if not cond:
        _failures += 1
        print("  FAIL  line %d %s" % (sys._getframe(1).f_lineno, note))


# ------------------------------------------------------------ synthetic scene
W, H_, FX = 320, 240, 190.68      # half the real size, to keep this quick
K = (FX, FX, (W - 1) / 2, (H_ - 1) / 2)
CAMERA = (0.28, 0.06, 0.33)
RATE = 12.0
ROCKS = ((3.2, 1.2, 0.36), (4.5, -0.9, 0.40), (6.0, 0.6, 0.45), (8.0, -0.5, 0.5))


def texture(x, y):
    """Soil: bumps from 5 cm to 1 m, the same place always the same colour."""
    out = np.zeros_like(x)
    for i, size in enumerate((1.0, 0.37, 0.13, 0.05)):
        a = 0.7 * i + 0.3
        out += np.sin(2 * math.pi * (x * math.cos(a) + y * math.sin(a)) / size + i) \
            * np.sin(2 * math.pi * (y * math.cos(a) - x * math.sin(a)) / size + 2 * i)
    return 110.0 + 22.0 * out


def render(x, y, yaw, rocks):
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H_, dtype=np.float32))
    left, down = -(u - K[2]) / FX, (v - K[3]) / FX
    c, s = math.cos(yaw), math.sin(yaw)
    ox = x + c * CAMERA[0] - s * CAMERA[1]
    oy = y + s * CAMERA[0] + c * CAMERA[1]
    dx, dy = c - s * left, s + c * left                  # per metre of depth
    with np.errstate(divide="ignore"):
        z = np.where(down > 1e-3, CAMERA[2] / down, np.inf)
    z = np.where(z < 20.0, z, np.inf)
    shade = np.ones_like(z)
    for rx, ry, r in rocks:
        ex, ey, ez = ox - rx, oy - ry, CAMERA[2] - r * 0.5
        a = dx * dx + dy * dy + down * down
        b = ex * dx + ey * dy - ez * down
        disc = b * b - a * (ex * ex + ey * ey + ez * ez - r * r)
        hit = np.where(disc > 0, (-b - np.sqrt(np.maximum(disc, 0))) / a, np.inf)
        nearer = (hit > 0.1) & (hit < z)
        z = np.where(nearer, hit, z)
        shade = np.where(nearer, 0.7, shade)
    far = ~np.isfinite(z)
    zz = np.where(far, 0.0, z)
    grey = np.where(far, 200.0, shade * texture(ox + zz * dx, oy + zz * dy))
    return grey, z.astype(np.float32)


def drive(rocks=ROCKS, seconds=5.0, speed=0.6, turn=0.15):
    """[(t, pose, grey image, depth)], weaving gently, with sensor noise."""
    rng = np.random.default_rng(1)
    frames, x, y, yaw, n = [], 0.0, 0.0, 0.0, 10
    for i in range(int(seconds * RATE)):
        t = i / RATE
        grey, depth = render(x, y, yaw, rocks)
        grey = np.clip(np.rint(grey + rng.normal(0, 1.3, grey.shape)), 0, 255)
        depth = depth + rng.normal(0, 0.005, depth.shape).astype(np.float32)
        w = turn * math.sin(1.2 * t)
        frames.append((t, (x, y, yaw, speed, w), grey.astype(np.uint8), depth))
        for _ in range(n):
            x += speed * math.cos(yaw) / RATE / n
            y += speed * math.sin(yaw) / RATE / n
            yaw += w / RATE / n
    return frames


def corrupt(frames, stream, kind, onset):
    """The same faults the injector applies, on arrays instead of messages."""
    rng, held, history, out = np.random.default_rng(2), {}, {}, []
    hit = {"rgb": ("rgb",), "depth": ("depth",), "all": ("rgb", "depth"), "": ()}[stream]
    for t, pose, grey, depth in frames:
        shown = {"rgb": grey, "depth": depth}
        for s in hit:
            memory = history.setdefault(s, History(LOOP_S))
            if t < onset:
                held[s] = shown[s]
                memory.add(t, shown[s])
            elif kind == "freeze":
                shown[s] = held[s]
            elif kind == "noisy_freeze":
                code = "mono8" if s == "rgb" else "32FC1"
                shown[s] = np.frombuffer(with_noise(held[s].tobytes(), code, rng),
                                         held[s].dtype).reshape(held[s].shape)
            elif kind == "loop":
                shown[s] = memory.replay(t, onset)
            else:
                shown[s] = None
        out.append((t, pose, shown))
    return out


def scored(frames, stream="", kind="", onset=None, slip=1.0):
    monitor, rows = FreezeMonitor(CAMERA[:2]), []
    monitor.k = F.shrink_intrinsics(K)
    shown = corrupt(frames, stream, kind, 1e9 if onset is None else onset)
    # Two spare poses, so that the last images are judged as well.
    t1, p1, _ = shown[-1]
    for t, (x, y, yaw, v, w), images in shown + [(t1 + 0.1, p1, {}), (t1 + 0.2, p1, {})]:
        for s, image in images.items():
            if image is not None:
                monitor.add_image(s, t, image)
        rows += monitor.add_pose(t, slip * x, slip * y, math.sin(yaw / 2),
                                 math.cos(yaw / 2), v, w)
    return rows, judge({"rows": rows, "fault_t": onset,
                        "truth": [(f[0], *f[1][:2]) for f in frames]})


CHECKS = ("timestamp", "colour_hash_2s", "hash_all", "repeat_all", "low_change", "motion")


def show(title, verdict):
    print("  %-22s" % title + "".join("%9s" % (
        "%dx" % r["false_alarms"] if r["false_alarms"] else
        "." if "detected" not in r else
        "%.2f s" % r["delay_s"] if r["detected"] else "missed")
        for r in (verdict[c] for c in CHECKS)))


def test_the_whole_table():
    frames = drive()
    print("  detection delay; '.' quiet as it should be; Nx = false alarms")
    print("  %-22s" % "" + "".join("%9s" % c[:8] for c in CHECKS))
    rows, healthy = scored(frames)
    show("healthy", healthy)
    for name in ("timestamp", "colour_hash_2s", "hash_all", "repeat_all", "motion"):
        CHECK(healthy[name]["false_alarms"] == 0, "healthy: " + name)
    for s in ("rgb", "depth"):
        votes = [r["motion"] for r in rows if r["s"] == s and r["motion"] is not None]
        print("  healthy %s motion: median %.2f, worst %.2f, %d of %d frames could tell"
              % (s, np.median(votes), min(votes), len(votes), len(frames)))
        CHECK(np.median(votes) > 0.8, s)

    caught = {"silence": ("timestamp",),
              "freeze": ("hash_all", "repeat_all", "motion"),
              "noisy_freeze": ("motion",),
              "loop": ("repeat_all",)}
    missed = {"silence": ("hash_all", "repeat_all"),
              "freeze": ("timestamp",),
              "noisy_freeze": ("timestamp", "colour_hash_2s", "hash_all", "repeat_all"),
              "loop": ("timestamp", "colour_hash_2s", "hash_all")}
    for stream in ("rgb", "depth", "all"):
        for kind in caught:
            _, verdict = scored(frames, stream, kind, onset=2.0)
            show("%s %s" % (stream, kind), verdict)
            for name in caught[kind]:
                CHECK(verdict[name]["detected"], "%s %s: %s" % (stream, kind, name))
            for name in missed[kind]:
                CHECK(not verdict[name]["detected"], "%s %s: %s" % (stream, kind, name))
    # Wheels that slip by 10 % are normal on soil and not a camera fault.
    _, slipping = scored(frames, slip=1.1)
    show("healthy, 10% slip", slipping)
    CHECK(slipping["motion"]["false_alarms"] == 0)


def test_open_ground_tells_nothing():
    frames = drive(rocks=(), seconds=3.0, turn=0.0)
    for kind in ("", "noisy_freeze"):
        rows, verdict = scored(frames, "depth" if kind else "", kind,
                               onset=1.0 if kind else None)
        show("flat " + (kind or "healthy"), verdict)
        depth = [r for r in rows if r["s"] == "depth"]
        CHECK(depth and all(r["motion"] is None for r in depth))
        # Frame differencing cannot tell these two apart: it calls both frozen.
        CHECK(verdict["low_change"]["false_alarms"] or verdict["low_change"].get("detected"))


def test_the_rim_of_a_ditch_is_not_a_frozen_camera():
    """Blending depth across the rim once made healthy images vote "frozen"."""
    f = 320.0 / math.tan(1.3962634 / 2.0)
    k = F.shrink_intrinsics((f, f, 319.5, 239.5))
    fall = ((np.arange(480) - 239.5) / f)[:, None] * np.ones((1, 640))
    height, top, rim, far = 0.78, 0.45, 11.0, 12.6

    def view(x):
        with np.errstate(divide="ignore", invalid="ignore"):
            on_top = np.where(fall > 0, (height - top) / fall, np.inf)
            floor = np.where(fall > 0, height / fall, np.inf)
        hit = x + on_top
        wall = far - x
        below = np.where(x + floor < far, floor,
                         np.where(height - wall * fall < top, wall, on_top))
        depth = np.where(hit < rim, on_top, below)
        return F.shrink_depth(np.where(depth < 20.0, depth, 0.0))

    told = 0
    for x in np.arange(3.0, 9.6, 0.1):
        old, new = view(x), view(x + 0.12)
        args = (old, k, (0.12, 0.0, 0.0), (0.28, 0.06))
        healthy, _ = F.motion_vote("depth", old, new, *args)
        frozen, _ = F.motion_vote("depth", old, old, *args)
        CHECK(healthy is None or healthy > 0.9, "healthy at x=%.1f: %s" % (x, healthy))
        CHECK(frozen is None or frozen < 0.1, "frozen at x=%.1f: %s" % (x, frozen))
        told += frozen is not None
    CHECK(told > 5, "a frozen camera must still show near the ditch wall")


def test_corruption():
    rng = np.random.default_rng(0)
    depth = np.array([1.0, np.inf, 2.0, np.nan], np.float32)
    out = np.frombuffer(with_noise(depth.tobytes(), "32FC1", rng), np.float32)
    CHECK(np.isinf(out[1]) and np.isnan(out[3]) and 0 < abs(out[0] - 1.0) < 0.05)
    grey = np.full(10000, 255, np.uint8)
    out = np.frombuffer(with_noise(grey.tobytes(), "rgb8", rng), np.uint8)
    CHECK(out.min() > 240, "noise must not wrap round to black")
    loop = History(1.0)
    for i in range(31):
        loop.add(i * 0.1, i)
    shown = [loop.replay(3.1 + i * 0.1 + 1e-6, 3.1) for i in range(20)]
    CHECK(shown[:10] == shown[10:] and len(set(shown)) == 10, shown)
    for streams in EXPERIMENT_STREAMS:
        for kind in ("silence", "freeze", "noisy_freeze", "loop"):
            CHECK("%s_%s" % (streams, kind) in FAILURE_SCENARIOS)


def test_distance_follows_the_path():
    track = [(0, 0, 0), (1, 1, 0), (2, 1, 1), (3, 1, 1)]
    CHECK(abs(distance(track, 0, 3) - 2.0) < 1e-9)
    CHECK(abs(distance(track, 1, 3) - 1.0) < 1e-9)


def test_varied_worlds():
    for world in WORLDS:
        with open(os.path.join(SRC, "drishti_sim", "worlds", world), encoding="utf-8") as fh:
            text = fh.read()
        for seed in range(5):
            r = generate(seed, world=world).randomisation
            root = ET.fromstring(re.sub(r"<!--.*?-->", "", world_text(text, r), flags=re.S))
            sun = [float(v) for v in root.find(".//light[@name='sun']/direction").text.split()]
            CHECK(abs(math.sqrt(sum(v * v for v in sun)) - 1.0) < 1e-3)
            CHECK(sun[2] < -0.4, "the sun must shine downwards")
            ground = root.find(".//model[@name='ground_plane']")
            for mu in ("mu", "mu2"):
                CHECK(abs(float(ground.find(".//" + mu).text) - r.ground_friction) < 1e-3)
            CHECK(root.find(".//scene/ambient").text.startswith("%.3f" % r.ambient))
            # Nothing else may change: same obstacles, same places.
            CHECK(len(root.findall(".//model")) == len(ET.fromstring(text).findall(".//model")))


def test_camera_place_matches_the_robot():
    with open(os.path.join(SRC, "drishti_description", "urdf",
                           "drishti.urdf.xacro"), encoding="utf-8") as fh:
        text = fh.read()

    def value(name):
        return float(re.search(r'name="%s"\s+value="([\d.-]+)"' % name, text).group(1))
    CHECK(FreezeMonitor().camera_xy == (value("camera_x"), value("stereo_baseline") / 2))


def main():
    for t in [v for k, v in sorted(globals().items()) if k.startswith("test_")]:
        t()
    print("\n%d checks, %d failures" % (_checks, _failures))
    if _failures == 0:
        print("freeze experiment: OK")
    return 1 if _failures else 0


if __name__ == "__main__":
    sys.exit(main())
