#!/usr/bin/env python3
"""apriltag_ros -> opennav_docking bridge.

apriltag_ros publishes each detected tag as a TF <camera optical frame> -> <tag frame> on /tf,
stamped with the image time. SimpleChargingDock wants geometry_msgs/PoseStamped on
detected_dock_pose. This node picks the tag's own TF message off /tf and republishes it as a pose
in the camera frame (the docking server transforms it into its fixed frame).

Why not a TF lookup on /detections: the tag TF arrives after the detection message, and under
sim load the timed lookup kept failing with "extrapolation into the future" (docking then aborted
with "Failed initial dock detection").
"""
import signal
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage


class TagToDockPose(Node):
    def __init__(self):
        super().__init__("tag_to_dock_pose")
        self.tag_frame = self.declare_parameter("tag_frame", "dock_tag").value
        out = self.declare_parameter("output_topic", "/detected_dock_pose").value
        self.pub = self.create_publisher(PoseStamped, out, 10)
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(TFMessage, "/tf", self.on_tf, tf_qos)
        self.count = 0

    def on_tf(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id != self.tag_frame:
                continue
            p = PoseStamped()
            p.header = tr.header                      # camera optical frame, image stamp
            p.pose.position.x = tr.transform.translation.x
            p.pose.position.y = tr.transform.translation.y
            p.pose.position.z = tr.transform.translation.z
            p.pose.orientation = tr.transform.rotation
            self.pub.publish(p)
            self.count += 1
            if self.count == 1:
                self.get_logger().info(f"first {self.tag_frame} detection in {tr.header.frame_id}")


def main():
    # Python handles SIGINT (KeyboardInterrupt) instead of rclpy shutting the context down under a
    # running spin (Jazzy race: "failed to initialize wait set"). Spin in 0.1 s slices so the
    # interrupt is delivered even when no messages arrive.
    # Install explicitly: a process started with SIGINT ignored (e.g. a background job) would
    # otherwise inherit SIG_IGN and never stop on Ctrl-C.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TagToDockPose()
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
