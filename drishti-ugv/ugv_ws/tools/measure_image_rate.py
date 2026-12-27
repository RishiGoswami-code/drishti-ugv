#!/usr/bin/env python3
"""How many camera frames reach a subscriber, in a running stack.

camera_info is tiny and leaves the simulator with every frame, so its count is
how many frames were made. The image count is how many arrived.

    python3 tools/measure_image_rate.py [simulated seconds]
"""
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

PAIRS = {
    "/camera/rgb/image_raw": "/camera/camera_info",
    "/camera/right/image_raw": "/camera/right/camera_info",
    "/camera/depth/image_rect_raw": "/camera/depth/camera_info",
}


def main() -> int:
    span = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init()
    node = rclpy.create_node("measure_image_rate", parameter_overrides=[
        Parameter("use_sim_time", value=True)])
    # As drishti_perception subscribes.
    image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    seen = {topic: set() for pair in PAIRS.items() for topic in pair}

    def recorder(topic):
        return lambda m: seen[topic].add(m.header.stamp.sec * 10**9
                                         + m.header.stamp.nanosec)

    for image, info in PAIRS.items():
        node.create_subscription(Image, image, recorder(image), image_qos)
        node.create_subscription(CameraInfo, info, recorder(info), 50)

    def newest():
        return max((max(s) for s in seen.values() if s), default=0)

    wall_end = time.monotonic() + 200.0
    while not all(seen.values()) and time.monotonic() < wall_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    start = newest()
    while newest() < start + span * 1e9 and time.monotonic() < wall_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    # Leave out the last instants: their images may still be on the way.
    end = newest() - 2 * 10**8
    for image, info in PAIRS.items():
        made = {s for s in seen[info] if start <= s <= end}
        got = {s for s in seen[image] if start <= s <= end}
        print("%-30s made %4d  arrived %4d  (%.0f%%)  over %.1f s" % (
            image, len(made), len(got),
            100.0 * len(got) / max(len(made), 1), (end - start) * 1e-9))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
