# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Depth image in, /camera/points out.

The cloud is derived here instead of being bridged from the simulator because:

  * Gazebo's own cloud is x-forward but is labelled with the optical frame, so
    every point lands 90 degrees away from where it is.
  * A depth fault must reach the costmap. With a separately bridged cloud, a
    frozen depth image left the obstacle map healthy.
"""
from __future__ import annotations

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from .geometry import unproject


class DepthCloudNode(Node):

    def __init__(self) -> None:
        super().__init__("depth_cloud")
        self.stride = int(self.declare_parameter("stride", 4).value)
        self.bridge = CvBridge()
        self.k = None
        self.pub = self.create_publisher(
            PointCloud2, "/camera/points", qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self.on_info,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, "/camera/depth/image_rect_raw", self.on_depth,
            qos_profile_sensor_data)

    def on_info(self, msg: CameraInfo) -> None:
        self.k = msg.k

    def on_depth(self, msg: Image) -> None:
        if self.k is None:
            return
        depth = np.asarray(
            self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough"),
            dtype=np.float32)
        if msg.encoding in ("16UC1", "mono16"):
            depth = depth / 1000.0
        points = unproject(depth, self.k[0], self.k[4], self.k[2], self.k[5],
                           self.stride)

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = len(points)
        out.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate("xyz")]
        out.point_step = 12
        out.row_step = 12 * len(points)
        out.is_dense = True
        out.data = points.tobytes()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DepthCloudNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
