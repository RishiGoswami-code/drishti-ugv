# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""When would each freeze check have stopped this drive?

    python -m drishti_eval.shadow results/*/shadow.json

Reads the per-frame numbers from the freeze monitor and applies each check's
limit afterwards, so every check is judged on the same drive. No ROS.

The limits below are starting values. They must be set on calibration seeds and
frozen before the reported runs; see the research plan.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence

STREAMS = ("rgb", "depth")


@dataclass(frozen=True)
class Limits:
    moving: float = 0.05            #: m/s or rad/s; a parked robot proves nothing
    silent_s: float = 0.30
    colour_hash_s: float = 2.0      #: the original design: colour only
    hash_s: float = 0.30
    repeat_s: float = 0.30
    diff_s: float = 0.30
    diff_rgb: float = 0.6           #: grey levels
    diff_depth: float = 0.006       #: m
    motion_s: float = 0.30          #: seconds of undisputed evidence


def _runs(rows, limit_s: float, bad: Callable[[dict], bool]) -> List[float]:
    """Start times of alarms: `bad` held for limit_s of driving time."""
    alarms, total, last, ringing = [], 0.0, None, False
    for r in rows:
        dt = 0.0 if last is None else min(r["t"] - last, 0.2)
        last = r["t"]
        if not bad(r):
            total, ringing = 0.0, False
        elif r["driving"]:
            total += dt
            if total >= limit_s and not ringing:
                alarms.append(r["t"])
                ringing = True
    return alarms


def _motion(rows, limit_s: float) -> List[float]:
    """Alarms once the evidence against motion outweighs that for it.

    Frames that cannot tell add nothing and take nothing away.
    """
    alarms, total, last, ringing = [], 0.0, None, False
    for r in rows:
        dt = 0.0 if last is None else min(r["t"] - last, 0.2)
        last = r["t"]
        if r["motion"] is None or not r["driving"]:
            continue
        total = min(max(total + dt * (1.0 - 2.0 * r["motion"]), 0.0),
                    2.0 * limit_s)
        if total >= limit_s and not ringing:
            alarms.append(r["t"])
        ringing = total >= limit_s
    return alarms


def _silent(rows, limit_s: float, end: float) -> List[float]:
    times = [r["t"] for r in rows] + [end]
    return [a + limit_s for a, b in zip(times, times[1:]) if b - a > limit_s]


def alarms(rows: Sequence[dict], end: float,
           limits: Limits = Limits()) -> Dict[str, List[float]]:
    """Every alarm time of every check, for one drive."""
    by_stream = {}
    for s in STREAMS:
        mine = sorted((r for r in rows if r["s"] == s), key=lambda r: r["t"])
        by_stream[s] = [dict(r, driving=(
            r["v"] is None or max(abs(r["v"]), abs(r["w"])) > limits.moving))
            for r in mine]

    def both(check):
        return sorted(t for s in STREAMS for t in check(s, by_stream[s]))

    # Both limits count driving time only, like perception.yaml does.
    return {
        "timestamp": both(lambda s, r: _silent(r, limits.silent_s, end)),
        "colour_hash_2s": _runs(by_stream["rgb"], limits.colour_hash_s,
                                lambda r: r["static"] > 0.0),
        "hash_all": both(lambda s, r: _runs(
            r, limits.hash_s, lambda x: x["static"] > 0.0)),
        "repeat_all": both(lambda s, r: _runs(
            r, limits.repeat_s, lambda x: x["repeat"] > 0.0)),
        "low_change": both(lambda s, r: _runs(
            r, limits.diff_s, lambda x: x["diff"] is not None
            and x["diff"] < getattr(limits, "diff_" + s))),
        "motion": both(lambda s, r: _motion(r, limits.motion_s)),
    }


def distance(track: Sequence[Sequence[float]], t0: float, t1: float) -> float:
    """Metres really driven between two times. `track` is (t, x, y)."""
    part = [p for p in track if t0 <= p[0] <= t1]
    return sum(math.dist(a[1:3], b[1:3]) for a, b in zip(part, part[1:]))


def judge(run: dict, limits: Limits = Limits()) -> Dict[str, dict]:
    """Per check: false alarms, delay and distance driven blind.

    An alarm before the fault, or in a run without one, is false. `blind_m`
    ends at the alarm; the distance needed to brake comes on top. Without an
    alarm it covers everything driven after the fault.
    """
    track = run["truth"]
    end = track[-1][0]
    onset: Optional[float] = run["fault_t"]
    out = {}
    for name, times in alarms(run["rows"], end, limits).items():
        hits = [] if onset is None else [t for t in times if t >= onset]
        entry = {"false_alarms": len(times) - len(hits),
                 "healthy_m": distance(track, track[0][0],
                                       end if onset is None else onset)}
        if onset is not None:
            entry["detected"] = bool(hits)
            entry["delay_s"] = hits[0] - onset if hits else None
            entry["blind_m"] = distance(track, onset, hits[0] if hits else end)
        out[name] = entry
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+", help="shadow.json files")
    for path in parser.parse_args(argv).runs:
        with open(path, encoding="utf-8") as fh:
            run = json.load(fh)
        print("%s  fault: %s" % (path, run["fault"] or "none"))
        for name, r in judge(run).items():
            text = "false alarms %d in %.1f m" % (r["false_alarms"], r["healthy_m"])
            if "detected" in r:
                text += (" | detected after %.2f s" % r["delay_s"]
                         if r["detected"] else " | MISSED")
                # Missed: the robot drove on after the recording ended.
                text += ", %s%.2f m blind" % (
                    "" if r["detected"] else "at least ", r["blind_m"])
            print("  %-15s %s" % (name, text))
    return 0


if __name__ == "__main__":
    sys.exit(main())
