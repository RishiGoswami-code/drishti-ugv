# Copyright 2026 The Vikings. Licensed under the Apache License, Version 2.0.
"""Fault injector for the T16-T19 failure scenarios.

Sits between the simulator and the stack. Subscribes to a source topic,
republishes it onto the name the stack actually consumes, and applies the
scheduled fault in between:

    /camera/rgb/image_raw  -->  [injector]  -->  /camera/rgb/image_raw
         (from the bridge)                        (as the stack sees it)

bringup.launch.py does the remapping (fault:=<scenario>): the real publisher is
moved to /raw/... and the injector republishes onto the real name, so nothing
downstream knows it is there.

Schedule times count from the moment the vehicle first moves, not from start-up,
whose length depends on the machine.

All schedule logic is in faults.py, which is tested. This file only applies it.

TWO THINGS IT MUST GET RIGHT

1. It logs the exact injection time on /fault_events. That timestamp is t0 for
   the stop-latency measurement (EVALUATION.md 2.1), so an injector that
   suppressed a topic without recording precisely when would make the whole
   Phase 5 acceptance criterion unmeasurable.

2. FREEZE replaces each arriving message with the held one and gives it the new
   message's stamp, so rate and stereo pairing stay exactly as they were. That is the point of
   the frozen-camera case: the stream stays live and starts lying, and a stack
   that only checks liveness sails past it. Restamping is the fault, not a bug.

!! UNVERIFIED !! Never executed in ROS.
"""
from __future__ import annotations

from array import array
from typing import Dict

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .corruption import History, with_noise
from .faults import LOOP_S, FaultKind, FaultSchedule, scenario


class FaultInjectorNode(Node):

    def __init__(self) -> None:
        super().__init__("fault_injector")

        self.declare_parameter("scenario", "T16_camera_dropout")
        self.declare_parameter("source_prefix", "raw")
        self.declare_parameter("onset", -1.0)
        self.declare_parameter("moving_speed", 0.05)

        name = self.get_parameter("scenario").value
        try:
            self.schedule: FaultSchedule = scenario(name)
        except KeyError as exc:
            self.get_logger().fatal(str(exc))
            raise
        onset = float(self.get_parameter("onset").value)
        if onset >= 0.0:
            self.schedule = self.schedule.starting_at(onset)

        self.prefix = self.get_parameter("source_prefix").value
        self.moving_speed = float(self.get_parameter("moving_speed").value)
        self.started = None                          # when it first moved
        self.held: Dict[str, object] = {}
        self.history: Dict[str, History] = {
            f.topic: History(LOOP_S) for f in self.schedule.faults
            if f.kind is FaultKind.LOOP}
        self.rng = np.random.default_rng(0)
        self.announced: Dict[str, bool] = {}

        self.events = self.create_publisher(
            String, "/fault_events", QoSProfile(depth=50))

        self.subs = {}
        self.pubs = {}
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        # Publishers appear one by one while the stack starts, so keep looking.
        self.create_timer(0.5, self.find_sources)

        self.get_logger().warn(
            "FAULT INJECTOR ACTIVE: scenario %s, %d fault(s) on %s. "
            "This run is a failure test; do not read its mission outcome as a "
            "navigation result." % (name, len(self.schedule.faults),
                                    ", ".join(self.schedule.topics())))
        for t, label in self.schedule.injection_times():
            self.get_logger().info("  t+%.1f s  %s" % (t, label))

    def find_sources(self) -> None:
        for topic in self.schedule.topics():
            if topic not in self.subs:
                self._bridge_topic(topic)

    def _bridge_topic(self, topic: str) -> None:
        """Subscribe to the shadowed source and republish onto `topic`.

        Type and reliability come from the real publisher, so the injector does
        not need to know what it is breaking. It publishes reliably, which every
        subscriber accepts.
        """
        source = "/%s%s" % (self.prefix, topic)
        found = self.get_publishers_info_by_topic(source)
        if not found:
            return
        type_name = found[0].topic_type
        msg_type = get_message(type_name)
        incoming = QoSProfile(
            depth=5, reliability=found[0].qos_profile.reliability)
        self.pubs[topic] = self.create_publisher(
            msg_type, topic,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self.subs[topic] = self.create_subscription(
            msg_type, source,
            lambda msg, tp=topic: self.on_message(tp, msg), incoming)
        self.get_logger().info("bridging %s -> %s (%s)"
                               % (source, topic, type_name))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        if self.started is None and abs(
                msg.twist.twist.linear.x) > self.moving_speed:
            self.started = self.now()

    def elapsed(self) -> float:
        """Seconds since the vehicle first moved; negative before that."""
        return -1.0 if self.started is None else self.now() - self.started

    def onset(self, topic: str) -> float:
        """When this topic's loop begins, in seconds after first movement."""
        return min(f.start_s for f in self.schedule.faults
                   if f.topic == topic and f.kind is FaultKind.LOOP)

    def announce(self, topic: str, kind: FaultKind, t: float) -> None:
        """Record the exact injection instant. This is t0 for stop latency."""
        key = "%s:%s" % (topic, kind.value)
        if self.announced.get(key):
            return
        self.announced[key] = True
        msg = String()
        # Absolute simulated time, comparable with every header stamp.
        msg.data = "%.6f %s %s" % (self.now(), kind.value, topic)
        self.events.publish(msg)
        self.get_logger().warn("INJECTED t+%.3f s  %s on %s"
                               % (t, kind.value, topic))

    def on_message(self, topic: str, msg) -> None:
        t = self.elapsed()
        stamp = None
        if isinstance(msg, Image):
            # By the picture's own time, so cameras failing together start on
            # the same frame.
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.started is not None:
                t = stamp - self.started
        kind = self.schedule.kind_for(topic, t)

        if kind is None:
            self.held[topic] = msg
            if topic in self.history:
                self.history[topic].add(stamp, msg)
            if topic in self.pubs:
                self.pubs[topic].publish(msg)
            return

        self.announce(topic, kind, t)

        if kind is FaultKind.SILENCE:
            return                                  # drop it entirely

        if kind is FaultKind.FREEZE:
            held = self.held.get(topic)
            if held is not None:
                if hasattr(held, "header"):
                    held.header.stamp = msg.header.stamp
                self.pubs[topic].publish(held)
            return

        if kind is FaultKind.NOISY_FREEZE:
            held = self.held.get(topic)
            if held is not None:
                # The held image keeps its own data: noise must not pile up.
                msg.data = array("B", with_noise(
                    bytes(held.data), held.encoding, self.rng))
                self.pubs[topic].publish(msg)
            return

        if kind is FaultKind.LOOP:
            old = self.history[topic].replay(stamp, stamp - t + self.onset(topic))
            if old is not None:
                old.header.stamp = msg.header.stamp
                self.pubs[topic].publish(old)
            return

        if kind is FaultKind.STALE_STAMP:
            held = self.held.get(topic)
            if held is not None and hasattr(held, "header") and hasattr(msg, "header"):
                # Fresh payload, frozen clock: age grows while messages keep
                # arriving.
                msg.header.stamp = held.header.stamp
            if topic in self.pubs:
                self.pubs[topic].publish(msg)
            return

        if kind is FaultKind.EMPTY:
            if topic in self.pubs:
                self.pubs[topic].publish(self._emptied(msg))
            return

        if kind is FaultKind.NAN:
            if topic in self.pubs:
                self.pubs[topic].publish(self._nanned(msg))
            return

    @staticmethod
    def _emptied(msg):
        """Structurally valid, semantically useless. T19's empty /plan."""
        if hasattr(msg, "poses"):
            msg.poses = []
        elif hasattr(msg, "detections"):
            msg.detections = []
        elif hasattr(msg, "data"):
            try:
                msg.data = type(msg.data)()
            except TypeError:
                pass
        return msg

    @staticmethod
    def _nanned(msg):
        """Non-finite values, to exercise the COMMAND_INVALID branch."""
        nan = float("nan")
        if hasattr(msg, "linear") and hasattr(msg, "angular"):
            msg.linear.x = nan
            msg.angular.z = nan
        elif hasattr(msg, "twist"):
            msg.twist.linear.x = nan
            msg.twist.angular.z = nan
        elif hasattr(msg, "data"):
            try:
                msg.data = nan
            except (TypeError, AssertionError):
                pass
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = FaultInjectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
