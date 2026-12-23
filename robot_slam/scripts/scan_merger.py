#!/usr/bin/env python3
"""Merge N planar LaserScans into one 360 deg LaserScan in a common frame (default base_link).

Replacement for ira_laser_tools (not released for Jazzy). Every input scan is projected to
Cartesian points, transformed to `output_frame` with the (static) sensor transform from TF,
points inside `body_box` (the robot itself) are dropped, and the result is re-binned to
polar keeping the closest return per bin. Bins without a return are +inf (REP-117).

Publishes on every scan of the first input topic, combined with the newest scan of each other
input if it is no older than `max_time_offset`. Parameters: config/scan_merger.yaml.
"""
import math
import signal

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanMerger(Node):
    def __init__(self):
        super().__init__("scan_merger")
        self.inputs = self.declare_parameter("input_topics", ["/scan_front", "/scan_rear"]).value
        out_topic = self.declare_parameter("output_topic", "/scan").value
        self.frame = self.declare_parameter("output_frame", "base_link").value
        self.a_min = self.declare_parameter("angle_min", -math.pi).value
        self.a_max = self.declare_parameter("angle_max", math.pi).value
        self.a_inc = self.declare_parameter("angle_increment", math.radians(0.5)).value
        self.r_min = self.declare_parameter("range_min", 0.1).value
        self.r_max = self.declare_parameter("range_max", 12.5).value
        self.max_dt = self.declare_parameter("max_time_offset", 0.15).value
        self.body = self.declare_parameter("body_box", [-0.38, 0.38, -0.28, 0.28]).value

        self.n_bins = int(round((self.a_max - self.a_min) / self.a_inc))
        self.latest = {}
        self.static_tf = {}      # frame_id -> (cos, sin, tx, ty) of the 2D sensor pose in output_frame
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, out_topic, qos_profile_sensor_data)
        for i, t in enumerate(self.inputs):
            self.create_subscription(LaserScan, t, lambda m, t=t, i=i: self.on_scan(t, i, m),
                                     qos_profile_sensor_data)
        self.get_logger().info(f"merging {self.inputs} -> {out_topic} [{self.frame}], {self.n_bins} bins")

    def sensor_pose(self, frame):
        if frame not in self.static_tf:
            try:
                tr = self.tf_buffer.lookup_transform(self.frame, frame, Time()).transform
            except tf2_ros.TransformException as e:
                self.get_logger().warn(f"waiting for TF {self.frame} <- {frame}: {e}",
                                       throttle_duration_sec=5.0)
                return None
            yaw = quat_to_yaw(tr.rotation)
            self.static_tf[frame] = (math.cos(yaw), math.sin(yaw), tr.translation.x, tr.translation.y)
        return self.static_tf[frame]

    def to_points(self, scan):
        pose = self.sensor_pose(scan.header.frame_id)
        if pose is None:
            return None
        r = np.asarray(scan.ranges, dtype=np.float32)
        a = scan.angle_min + np.arange(r.size, dtype=np.float32) * scan.angle_increment
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        r, a = r[ok], a[ok]
        xs, ys = r * np.cos(a), r * np.sin(a)
        c, s, tx, ty = pose
        return c * xs - s * ys + tx, s * xs + c * ys + ty

    def on_scan(self, topic, index, msg):
        self.latest[topic] = msg
        if index != 0:
            return
        t_ref = Time.from_msg(msg.header.stamp)
        xs, ys = [], []
        for t in self.inputs:
            m = self.latest.get(t)
            if m is None:
                continue
            if abs((t_ref - Time.from_msg(m.header.stamp)).nanoseconds) * 1e-9 > self.max_dt:
                continue
            pts = self.to_points(m)
            if pts is None:
                return
            xs.append(pts[0])
            ys.append(pts[1])
        if not xs:
            return
        x, y = np.concatenate(xs), np.concatenate(ys)
        bx0, bx1, by0, by1 = self.body
        keep = ~((x > bx0) & (x < bx1) & (y > by0) & (y < by1))
        x, y = x[keep], y[keep]
        rng = np.hypot(x, y)
        ang = np.arctan2(y, x)
        keep = (rng >= self.r_min) & (rng <= self.r_max) & (ang >= self.a_min) & (ang < self.a_max)
        idx = ((ang[keep] - self.a_min) / self.a_inc).astype(np.int64)
        idx = np.clip(idx, 0, self.n_bins - 1)
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)
        np.minimum.at(ranges, idx, rng[keep].astype(np.float32))

        out = LaserScan()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        out.angle_min = float(self.a_min)
        out.angle_max = float(self.a_min + (self.n_bins - 1) * self.a_inc)
        out.angle_increment = float(self.a_inc)
        out.time_increment = 0.0
        out.scan_time = msg.scan_time
        out.range_min = float(self.r_min)
        out.range_max = float(self.r_max)
        out.ranges = ranges.tolist()
        self.pub.publish(out)


def main():
    # Python handles SIGINT (KeyboardInterrupt) instead of rclpy shutting the context down under a
    # running spin (Jazzy race: "failed to initialize wait set"). Spin in 0.1 s slices so the
    # interrupt is delivered even when no messages arrive.
    # Install explicitly: a process started with SIGINT ignored (e.g. a background job) would
    # otherwise inherit SIG_IGN and never stop on Ctrl-C.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ScanMerger()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
