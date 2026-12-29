# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Watches the camera streams and reports every freeze check, acting on none.

    /camera/rgb/image_raw, /camera/depth/image_rect_raw, /odom
        -->  /perception/freeze_scores   one JSON line per frame

For the experiment: all checks see the same drive, and the limits are applied
afterwards by drishti_eval/shadow.py. The logic is in freeze_monitor.py.
"""
from __future__ import annotations

import json

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .freeze_checks import shrink_intrinsics
from .freeze_monitor import FreezeMonitor


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class FreezeMonitorNode(Node):

    def __init__(self) -> None:
        super().__init__("freeze_monitor")
        def number(name, default):
            return float(self.declare_parameter(name, default).value)

        # Left camera on the vehicle, as in drishti.urdf.xacro.
        self.monitor = FreezeMonitor(
            (number("camera_x", 0.28), number("camera_y", 0.06)),
            number("min_travel", 0.10), number("min_turn", 0.06),
            number("memory", 2.0))
        self.bridge = CvBridge()

        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(
            String, "/perception/freeze_scores", QoSProfile(depth=200))
        self.create_subscription(
            Image, "/camera/rgb/image_raw", lambda m: self.on_image("rgb", m), sensor)
        self.create_subscription(
            Image, "/camera/depth/image_rect_raw",
            lambda m: self.on_image("depth", m), sensor)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, sensor)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)

    def on_info(self, msg: CameraInfo) -> None:
        self.monitor.k = shrink_intrinsics((msg.k[0], msg.k[4], msg.k[2], msg.k[5]))

    def on_odom(self, msg: Odometry) -> None:
        q, p, v = msg.pose.pose.orientation, msg.pose.pose.position, msg.twist.twist
        for row in self.monitor.add_pose(
                seconds(msg.header.stamp), p.x, p.y, q.z, q.w,
                v.linear.x, v.angular.z):
            self.pub.publish(String(data=json.dumps(row)))

    def on_image(self, kind: str, msg: Image) -> None:
        image = np.asarray(self.bridge.imgmsg_to_cv2(
            msg, "bgr8" if kind == "rgb" else "passthrough"))
        if kind == "depth" and msg.encoding in ("16UC1", "mono16"):
            image = image * 0.001
        self.monitor.add_image(kind, seconds(msg.header.stamp), image)


def main(args=None):
    rclpy.init(args=args)
    node = FreezeMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
