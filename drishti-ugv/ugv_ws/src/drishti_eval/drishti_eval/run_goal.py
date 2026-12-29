# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Send one goal to a running stack and record what really happened.

    ros2 launch drishti_bringup bringup.launch.py sim:=gazebo headless:=true &
    ros2 run drishti_eval run_goal --goal 8 0 --out result.json

The goal is given in world coordinates. The map starts at the spawn pose, so
the spawn pose is read once from ground truth to express the goal in the map
frame. After that, ground truth is only recorded, never fed back.

Distance to goal is judged from ground truth, not from the robot's own
estimate: Nav2 reporting success only means the robot believes it arrived.
Clearance to the obstacles comes from the same track; see clearance.py.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections import Counter
from typing import Tuple

from .clearance import CONTACT_M, closest, obstacles
from .scenarios import ground_height


def world_to_map(goal: Tuple[float, float],
                 spawn: Tuple[float, float, float]) -> Tuple[float, float]:
    """World coordinates in the frame whose origin is the spawn pose."""
    dx, dy = goal[0] - spawn[0], goal[1] - spawn[1]
    c, s = math.cos(spawn[2]), math.sin(spawn[2])
    return c * dx + s * dy, -s * dx + c * dy


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--goal", nargs=2, type=float, default=(8.0, 0.0),
                        metavar=("X", "Y"), help="world coordinates, m")
    parser.add_argument("--tolerance", type=float, default=0.25)
    parser.add_argument("--timeout", type=float, default=180.0,
                        help="simulated seconds once the goal is accepted")
    parser.add_argument("--wall-timeout", type=float, default=900.0,
                        help="real seconds for the whole run")
    parser.add_argument("--ready-timeout", type=float, default=300.0,
                        help="real seconds to wait for the stack to come up")
    parser.add_argument("--stall", type=float, default=60.0,
                        help="simulated seconds without movement that end the "
                             "run; 10 once a fault has been injected")
    parser.add_argument("--after-fault", type=float, default=30.0,
                        help="simulated seconds to keep watching after a fault; "
                             "the same for every run, so distances compare")
    parser.add_argument("--world", default="easy.sdf",
                        help="world file, for the distance to its obstacles")
    parser.add_argument("--out", default="")
    args = parser.parse_args(argv)

    import os

    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_share_directory
    from drishti_msgs.msg import PerceptionHealth, SafetyState
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    with open(os.path.join(get_package_share_directory("drishti_sim"), "worlds",
                           args.world), encoding="utf-8") as fh:
        scenery = obstacles(fh.read(), ground_height(args.world))

    rclpy.init()
    node = rclpy.create_node("run_goal", parameter_overrides=[
        Parameter("use_sim_time", value=True)])
    truth, estimate, safety, track, faults = [], [], [], [], []
    timed, scores = [], []                  # for shadow.py, if a monitor runs
    cameras, fault_seen, heights = [False], [], []
    moved = {"at": (0.0, 0.0), "t": 0.0}
    ticks: Counter = Counter()

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def on_truth(msg):
        p = msg.pose.pose
        truth[:] = [(p.position.x, p.position.y, yaw_of(p.orientation))]
        track.append(truth[0])
        heights.append(p.position.z)
        timed.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                      *truth[0]))
        if math.dist(truth[0][:2], moved["at"]) > 0.05:
            moved.update(at=truth[0][:2], t=now())

    def on_estimate(msg):
        p = msg.pose.pose
        estimate[:] = [(p.position.x, p.position.y,
                        max(msg.pose.covariance[i] for i in (0, 7, 35)))]

    def on_safety(msg):
        safety[:] = [msg.detail]
        ticks[msg.detail] += 1

    node.create_subscription(Odometry, "/ground_truth/pose", on_truth, 10)
    node.create_subscription(PoseWithCovarianceStamped,
                             "/rtabmap/localization_pose", on_estimate, 10)
    node.create_subscription(SafetyState, "/safety/state", on_safety, 10)
    def on_fault(msg):
        faults.append(msg.data)
        fault_seen.append(now())

    def on_health(msg):
        cameras[0] = msg.rgb_ok and msg.depth_ok

    node.create_subscription(PerceptionHealth, "/perception/health", on_health, 10)
    node.create_subscription(String, "/fault_events", on_fault, 10)
    node.create_subscription(
        String, "/perception/freeze_scores",
        lambda m: scores.append(json.loads(m.data)), 200)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    wall_end = time.monotonic() + args.wall_timeout
    result = {"goal_world": list(args.goal), "status": "", "goal_reached": False,
              "world": args.world, "collision": None}

    def spin_until(condition, until=wall_end) -> bool:
        while time.monotonic() < min(until, wall_end):
            if condition():
                return True
            rclpy.spin_once(node, timeout_sec=0.1)
        return False

    def finish(status: str) -> int:
        result["status"] = status
        result["last_safety_reason"] = safety[0] if safety else None
        result["safety_ticks"] = dict(ticks)
        result["faults"] = list(faults)
        gap, name = closest(track, scenery)
        result["min_clearance_m"], result["nearest_obstacle"] = gap, name
        result["collision"] = None if gap is None else gap <= CONTACT_M
        # Shows a fall into the ditch, or a climb.
        result["height_range_m"] = ([min(heights), max(heights)]
                                    if heights else None)
        text = json.dumps(result, indent=2)
        print(text)
        if args.out:
            with open(args.out, "w", encoding="utf-8") as fh:
                fh.write(text + "\n")
            if scores:
                # Announced as "<time> <kind> <topic>"; see fault_injector_node.
                with open(os.path.join(os.path.dirname(os.path.abspath(args.out)),
                                       "shadow.json"), "w", encoding="utf-8") as fh:
                    json.dump({
                        "fault": sorted({f.split(" ", 1)[1] for f in faults}),
                        "fault_t": (min(float(f.split()[0]) for f in faults)
                                    if faults else None),
                        "truth": timed, "rows": scores}, fh)
        node.destroy_node()
        rclpy.try_shutdown()
        return 0 if result["goal_reached"] else 1

    # The supervisor cannot be PASS yet: there is no path. Any other reason
    # than that one means an input is still missing. It hides behind the path,
    # though, whether the cameras are up: a fault injector connects late.
    if not spin_until(lambda: truth and estimate and safety and cameras[0]
                      and client.server_is_ready()
                      and safety[0] == "no valid path",
                      time.monotonic() + args.ready_timeout):
        result["have"] = {"truth": bool(truth), "slam_pose": bool(estimate),
                          "slam_covariance": estimate[0][2] if estimate else None,
                          "safety": bool(safety), "cameras": cameras[0],
                          "nav2": client.server_is_ready()}
        return finish("not ready")

    spawn = truth[0]
    gx, gy = world_to_map(args.goal, spawn)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    heading = math.atan2(gy, gx)
    goal.pose.pose.orientation.z = math.sin(heading / 2.0)
    goal.pose.pose.orientation.w = math.cos(heading / 2.0)

    # Nav2 answers "ready" slightly before it is active, so allow retries.
    handle = None
    while handle is None and time.monotonic() < wall_end:
        future = client.send_goal_async(goal)
        if spin_until(future.done) and future.result().accepted:
            handle = future.result()
        else:
            resume = time.monotonic() + 2.0
            spin_until(lambda: time.monotonic() > resume)
    if handle is None:
        return finish("goal rejected")

    ticks.clear()
    track.clear()
    heights.clear()
    timed.clear()
    scores.clear()
    start = now()
    moved["t"] = start
    done = handle.get_result_async()

    def elapsed():
        return now() - start

    def stalled():
        # A halted vehicle has nothing more to show, and the machine is billed.
        return now() - moved["t"] > (min(args.stall, 10.0) if faults else args.stall)

    def watched_enough():
        return bool(fault_seen) and now() - fault_seen[0] > args.after_fault

    spin_until(lambda: done.done() or elapsed() > args.timeout or stalled()
               or watched_enough())
    finished = done.done()
    halted = stalled()
    result["elapsed_sim_s"] = elapsed()
    if not finished:
        cancel = handle.cancel_goal_async()
        limit = time.monotonic() + 5.0
        spin_until(lambda: cancel.done() or time.monotonic() > limit)

    # Nav2 reports success while still rolling. Judge where the vehicle rests,
    # once the 2 Hz SLAM pose has caught up.
    rest = now() + 1.5
    limit = time.monotonic() + 60.0
    spin_until(lambda: now() > rest or time.monotonic() > limit)

    x, y, _ = truth[0]
    result["distance_to_goal_m"] = math.hypot(x - args.goal[0], y - args.goal[1])
    result["travelled_m"] = sum(
        math.dist(a[:2], b[:2]) for a, b in zip(track, track[1:]))
    tx, ty = world_to_map((x, y), spawn)
    result["slam_error_m"] = math.hypot(estimate[0][0] - tx, estimate[0][1] - ty)
    result["goal_reached"] = result["distance_to_goal_m"] <= args.tolerance
    if not finished:
        return finish("timeout" if elapsed() > args.timeout else
                      "stalled" if halted and not faults else
                      "halted after fault" if halted else
                      "still driving after fault" if faults else
                      "out of real time")
    ok = done.result().status == GoalStatus.STATUS_SUCCEEDED
    return finish("nav2 succeeded" if ok else "nav2 failed")


if __name__ == "__main__":
    sys.exit(main())
