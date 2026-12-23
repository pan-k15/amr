"""Simulated battery: sensor_msgs/BatteryState on /battery_state.

Drains with distance travelled (|v| from odometry integrated over time) plus a small idle drain,
and charges while the robot sits on the dock (base_footprint within dock_radius of the docked
pose in the map frame and not moving). Parameters: config/tasks.yaml (fake_battery).
"""
import math
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
import tf2_ros


class FakeBattery(Node):
    def __init__(self):
        super().__init__("fake_battery")
        p = self.declare_parameter
        self.level = float(p("initial_percentage", 1.0).value)
        self.drain_per_m = float(p("drain_per_meter", 0.0005).value)
        self.idle_drain = float(p("idle_drain_per_s", 0.00005).value)
        self.charge_rate = float(p("charge_per_s", 0.01).value)
        self.capacity = float(p("capacity_ah", 40.0).value)
        self.voltage = float(p("nominal_voltage", 48.0).value)
        rate = float(p("rate", 1.0).value)
        self.dock_xy = [float(v) for v in p("dock_pose", [-4.03, -4.0]).value]
        self.dock_radius = float(p("dock_radius", 0.12).value)
        self.global_frame = p("global_frame", "map").value
        self.base_frame = p("base_frame", "base_footprint").value
        odom_topic = p("odom_topic", "/odometry/filtered").value

        self.distance = 0.0          # m since start
        self.speed = 0.0
        self.last_odom_t = None
        self.last_tick = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(BatteryState, "/battery_state", 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"battery {self.level * 100:.0f}%, drain {self.drain_per_m * 100:.2f}%/m, "
                               f"charge {self.charge_rate * 100:.1f}%/s at dock {self.dock_xy}")

    def on_odom(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        if self.last_odom_t is not None and t > self.last_odom_t:
            dt = t - self.last_odom_t
            d = v * dt
            self.distance += d
            self.level -= d * self.drain_per_m
        self.last_odom_t = t
        self.speed = v

    def docked(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return False
        dx = tr.transform.translation.x - self.dock_xy[0]
        dy = tr.transform.translation.y - self.dock_xy[1]
        return math.hypot(dx, dy) < self.dock_radius and self.speed < 0.02

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last_tick is None else max(0.0, now - self.last_tick)
        self.last_tick = now
        charging = self.docked()
        if charging:
            self.level += self.charge_rate * dt
        else:
            self.level -= self.idle_drain * dt
        self.level = min(1.0, max(0.0, self.level))

        m = BatteryState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.base_frame
        m.percentage = float(self.level)
        m.voltage = self.voltage * (0.9 + 0.1 * self.level)
        m.capacity = self.capacity
        m.design_capacity = self.capacity
        m.charge = self.capacity * self.level
        m.current = 10.0 if charging else -5.0 * (1.0 if self.speed > 0.02 else 0.2)
        m.present = True
        m.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        m.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        if charging:
            m.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_FULL if self.level >= 1.0
                                     else BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        else:
            m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub.publish(m)


def main():
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FakeBattery()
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
