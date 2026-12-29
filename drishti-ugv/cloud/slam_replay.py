#!/usr/bin/env python3
"""Replay a drive's stereo images through RTAB-Map with other settings.

    python3 slam_replay.py rtabmap.db shadow.json out.json

A drive takes 20 minutes, a replay seconds, and every setting sees the same
images. For each step between two map nodes it reports how far the wheels and
SLAM were from what the vehicle really did. Needs rtabmap-reprocess.
"""
import json
import math
import sqlite3
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

SETTINGS = {
    "as recorded": {},
    "variance 0.005": {"Vis/PnPMaxVariance": "0.005"},
    "variance 0.01": {"Vis/PnPMaxVariance": "0.01"},
    "variance 0.02": {"Vis/PnPMaxVariance": "0.02"},
    "variance 0.05": {"Vis/PnPMaxVariance": "0.05"},
    "depth 4 m": {"Vis/MaxDepth": "4"},
    "depth 6 m": {"Vis/MaxDepth": "6"},
    "depth 10 m": {"Vis/MaxDepth": "10"},
    "spread features": {"Vis/GridRows": "4", "Vis/GridCols": "4"},
    "inliers 40": {"Vis/MinInliers": "40"},
    "inliers 12": {"Vis/MinInliers": "12"},
    "3D-3D": {"Vis/EstimationType": "0"},
    "window 60": {"Vis/CorGuessWinSize": "60"},
    "window 200": {"Vis/CorGuessWinSize": "200"},
    "window off": {"Vis/CorGuessWinSize": "0"},
    "optical flow": {"Vis/CorType": "1"},
    "no bundle adjustment": {"Vis/BundleAdjustment": "0"},
    "depth 6 m, spread": {"Vis/MaxDepth": "6", "Vis/GridRows": "4",
                          "Vis/GridCols": "4"},
    "depth 6 m, window 200": {"Vis/MaxDepth": "6", "Vis/CorGuessWinSize": "200"},
}


def pose(blob):
    """x, y, yaw from RTAB-Map's 3 x 4 float matrix."""
    m = struct.unpack("<12f", blob)
    return m[3], m[7], math.atan2(m[4], m[0])


def between(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy,
            math.remainder(b[2] - a[2], 2.0 * math.pi))


def error(step, truth):
    return [round(math.hypot(step[0] - truth[0], step[1] - truth[1]), 4),
            round(math.degrees(math.remainder(step[2] - truth[2], 2 * math.pi)), 2)]


def steps(db, track):
    """(time, wheel error, SLAM error, SLAM - wheels) for neighbouring nodes."""
    con = sqlite3.connect(str(db))
    nodes = {i: (t, pose(p)) for i, t, p in con.execute(
        "SELECT id, stamp, pose FROM Node WHERE pose IS NOT NULL") if p}
    out = []
    for a, b, t in con.execute("SELECT from_id, to_id, transform FROM Link "
                               "WHERE type = 0 AND from_id < to_id ORDER BY from_id"):
        if a not in nodes or b not in nodes or not t:
            continue
        real = between(*(min(track, key=lambda q: abs(q[0] - nodes[n][0]))[1:4]
                         for n in (a, b)))
        wheels = between(nodes[a][1], nodes[b][1])
        out.append([round(nodes[b][0], 2), error(wheels, real),
                    error(pose(t), real), error(pose(t), wheels)])
    con.close()
    return out


def main():
    db, shadow, out = map(Path, sys.argv[1:4])
    track = json.loads(shadow.read_text())["truth"]
    results = {"drive": steps(db, track)}
    with tempfile.TemporaryDirectory() as tmp:
        for name, changes in SETTINGS.items():
            made = Path(tmp) / "out.db"
            made.unlink(missing_ok=True)
            args = [x for k, v in changes.items() for x in ("--" + k, v)]
            try:
                run = subprocess.run(
                    ["rtabmap-reprocess", *args, str(db), str(made)],
                    capture_output=True, text=True, timeout=120)
                results[name] = steps(made, track)
            except (sqlite3.Error, subprocess.TimeoutExpired) as problem:
                results[name] = []
                print("%s failed: %s" % (name, problem))
                continue
            if name == "as recorded":
                print(run.stdout[-1500:], run.stderr[-1500:])
    out.write_text(json.dumps(results))
    for name, rows in results.items():
        if not rows:
            print("%-24s no steps" % name)
            continue
        print("%-24s %3d steps | worst %.3f m %5.1f deg | total %.3f m | "
              "left to the wheels %d" % (
                  name, len(rows), max(r[2][0] for r in rows),
                  max(abs(r[2][1]) for r in rows), sum(r[2][0] for r in rows),
                  sum(r[3][0] < 0.0005 and abs(r[3][1]) < 0.03 for r in rows)))


if __name__ == "__main__":
    main()
