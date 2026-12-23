"""Mission runner: drives queued routes of named stations with nav2_simple_commander.

* Stations and routes: config/stations.yaml (param stations_file).
* At start `default_route` is queued `loops` times (0 = forever).
* More routes can be queued at runtime: std_msgs/String route name on /mission_request
  (mission_api.py does this from HTTP).
* Status: JSON std_msgs/String on /mission_status.
* Battery: below `battery_low` the current leg is cancelled, the robot docks (opennav_docking
  DockRobot, navigating to the staging pose first), charges to `battery_resume`, undocks and
  repeats the interrupted leg.
* Robustness: goal requests time out instead of blocking forever, a leg that runs longer than
  `max_leg_time` is cancelled, and if Nav2 is reset by its lifecycle manager (bond timeout) the
  runner waits for it to come back instead of burning retries.
* Debug: `kill -USR1 <pid>` prints the Python stacks of all threads to stderr.
"""
from collections import deque
import faulthandler
import json
import math
import signal
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
import yaml


class MissionRunner(BasicNavigator):
    def __init__(self):
        super().__init__(node_name="mission_runner")
        p = self.declare_parameter
        stations_file = p("stations_file", "").value
        self.default_route = p("default_route", "pickup_drop").value
        self.loops = int(p("loops", 2).value)
        self.dwell = float(p("dwell_time", 3.0).value)
        self.low = float(p("battery_low", 0.20).value)
        self.resume = float(p("battery_resume", 0.90).value)
        self.localizer = p("localizer", "amcl").value
        status_rate = float(p("status_rate", 2.0).value)
        self.request_timeout = float(p("request_timeout", 10.0).value)   # s wall, goal accept / cancel
        self.max_leg_time = float(p("max_leg_time", 600.0).value)        # s sim, per navigation / dock task
        self.charge_timeout = float(p("charge_timeout", 20.0).value)     # s sim docked without charge -> re-dock

        with open(stations_file) as f:
            cfg = yaml.safe_load(f)
        self.stations = cfg["stations"]
        self.routes = cfg["routes"]
        self.dock = self.stations["dock"]
        for name, legs in self.routes.items():
            missing = [s for s in legs if s not in self.stations]
            if missing:
                raise ValueError(f"route {name}: unknown stations {missing}")

        self.queue = deque()
        self.battery = None
        self.mstatus = {"state": "starting", "route": None, "station": None, "leg": None,
                        "loops_done": 0, "loops_clean": 0, "legs_done": 0, "legs_failed": 0, "docks": 0,
                        "queue": [], "battery": None, "last_event": ""}
        self.create_subscription(BatteryState, "/battery_state", self.on_battery, 10)
        self.create_subscription(String, "/mission_request", self.on_request, 10)
        self.status_pub = self.create_publisher(String, "/mission_status", 10)
        # steady clock: status keeps flowing (and shows sim_time) even if the sim clock stalls
        self.create_timer(1.0 / status_rate, self.publish_status, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.nav_state_client = self.create_client(GetState, "/bt_navigator/get_state")

    # ---------------------------------------------------------------- callbacks
    def on_battery(self, msg):
        self.battery = msg.percentage

    def on_request(self, msg):
        name = msg.data.strip()
        if name not in self.routes:
            self.event(f"rejected request '{name}': unknown route (known: {list(self.routes)})", warn=True)
            return
        self.queue.append(name)
        self.event(f"queued route '{name}'")

    def publish_status(self):
        self.mstatus["queue"] = list(self.queue)
        self.mstatus["battery"] = None if self.battery is None else round(self.battery, 3)
        self.mstatus["sim_time"] = round(self.get_clock().now().nanoseconds * 1e-9, 1)
        self.status_pub.publish(String(data=json.dumps(self.mstatus)))

    # ---------------------------------------------------------------- helpers
    def event(self, text, warn=False):
        self.mstatus["last_event"] = text
        (self.warn if warn else self.info)(text)

    def set_state(self, state, **kw):
        self.mstatus["state"] = state
        self.mstatus.update(kw)
        self.publish_status()

    def pose(self, st):
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(st["x"])
        ps.pose.position.y = float(st["y"])
        ps.pose.orientation.z = math.sin(st["yaw"] / 2.0)
        ps.pose.orientation.w = math.cos(st["yaw"] / 2.0)
        return ps

    def battery_low(self):
        return self.battery is not None and self.battery < self.low

    def spin_for(self, seconds):
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_task(self):
        end = self.get_clock().now().nanoseconds + self.max_leg_time * 1e9
        while not self.isTaskComplete():
            if self.get_clock().now().nanoseconds > end:
                self.event(f"task exceeded max_leg_time {self.max_leg_time:.0f}s, cancelling", warn=True)
                self.cancelTask()
                self.status = GoalStatus.STATUS_ABORTED
                self.result_future = None
                break
        return self.getResult()

    # ------------------------------------------------- non-blocking replacements for BasicNavigator
    # BasicNavigator waits for goal acceptance without a timeout; a request lost while Nav2 is being
    # reset by its lifecycle manager then blocks the runner forever.
    def _send(self, client, goal, label):
        self.result_future = None
        if not client.wait_for_server(timeout_sec=self.request_timeout):
            self.event(f"{label}: action server not available", warn=True)
            return False
        self.info(f"{label}...")
        fut = client.send_goal_async(goal, self._feedbackCallback)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self.request_timeout)
        if not fut.done():
            self.event(f"{label}: no answer in {self.request_timeout:.0f}s", warn=True)
            return False
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            self.event(f"{label}: rejected", warn=True)
            return False
        self.result_future = self.goal_handle.get_result_async()
        return True

    def goToPose(self, pose, behavior_tree=""):
        goal = NavigateToPose.Goal(pose=pose, behavior_tree=behavior_tree)
        return self._send(self.nav_to_pose_client, goal,
                          f"navigate to ({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})")

    def dockRobotByID(self, dock_id, nav_to_dock=True):
        goal = DockRobot.Goal(use_dock_id=True, dock_id=dock_id, navigate_to_staging_pose=nav_to_dock)
        return self._send(self.docking_client, goal, f"dock at '{dock_id}'")

    def undockRobot(self, dock_type=""):
        return self._send(self.undocking_client, UndockRobot.Goal(dock_type=dock_type), "undock")

    def cancelTask(self):
        if self.result_future and self.goal_handle:
            fut = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=self.request_timeout)

    def nav2_active(self):
        if not self.nav_state_client.wait_for_service(timeout_sec=2.0):
            return False
        fut = self.nav_state_client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self.request_timeout)
        return fut.done() and fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE

    def wait_for_nav2(self):
        """After a failure: if Nav2 was reset (bond timeout), wait until its lifecycle manager restarts it."""
        if self.nav2_active():
            return False
        prev = self.mstatus["state"]
        self.set_state("waiting_for_nav2")
        self.event("Nav2 is not active (reset by lifecycle manager?), waiting", warn=True)
        start = time.monotonic()
        while rclpy.ok() and not self.nav2_active():
            self.spin_for(1.0)
        self.event(f"Nav2 active again after {time.monotonic() - start:.0f}s wall")
        self.set_state(prev)
        return True

    # ---------------------------------------------------------------- actions
    def go_to(self, name):
        """'ok' | 'low_battery' | 'failed'"""
        if not self.goToPose(self.pose(self.stations[name])):
            return "failed"
        end = self.get_clock().now().nanoseconds + self.max_leg_time * 1e9
        while not self.isTaskComplete():
            if self.battery_low():
                self.cancelTask()
                self.wait_task()
                return "low_battery"
            if self.get_clock().now().nanoseconds > end:
                self.event(f"leg to {name} exceeded max_leg_time, cancelling", warn=True)
                self.cancelTask()
                self.wait_task()
                return "failed"
        return "ok" if self.getResult() == TaskResult.SUCCEEDED else "failed"

    def recharge(self):
        self.event(f"battery {self.battery * 100:.0f}% < {self.low * 100:.0f}%: going to dock")
        for attempt in range(1, 4):
            self.set_state("docking")
            if self.dockRobotByID(self.dock["dock_id"], nav_to_dock=True) and \
                    self.wait_task() == TaskResult.SUCCEEDED:
                break
            self.event(f"docking attempt {attempt} failed", warn=True)
            self.spin_for(2.0)
        else:
            self.event("could not dock after 3 attempts; waiting 30 s and retrying", warn=True)
            self.spin_for(30.0)
            return
        self.mstatus["docks"] += 1
        self.set_state("charging")
        self.event("docked, charging")
        # dock reported success but no charge (e.g. stopped short of the contacts): re-dock
        best, since = self.battery or 0.0, self.get_clock().now().nanoseconds
        while rclpy.ok() and (self.battery is None or self.battery < self.resume):
            self.spin_for(1.0)
            if self.battery is not None and self.battery > best + 1e-3:
                best, since = self.battery, self.get_clock().now().nanoseconds
            elif self.get_clock().now().nanoseconds - since > self.charge_timeout * 1e9:
                self.event(f"no charge for {self.charge_timeout:.0f}s after docking: undocking to retry", warn=True)
                self.undockRobot(self.dock.get("dock_type", ""))
                self.wait_task()
                return
        self.set_state("undocking")
        self.undockRobot(self.dock.get("dock_type", ""))
        if self.wait_task() != TaskResult.SUCCEEDED:
            self.event("undock reported failure; continuing", warn=True)
        self.event(f"charged to {self.battery * 100:.0f}%, resuming")

    def run_route(self, route):
        """Run one route; returns the number of skipped legs."""
        legs = self.routes[route]
        i = 0
        failures = 0
        skipped = 0
        while i < len(legs) and rclpy.ok():
            station = legs[i]
            if self.battery_low():
                self.recharge()
                continue
            self.set_state("navigating", route=route, station=station, leg=f"{i + 1}/{len(legs)}")
            result = self.go_to(station)
            if result == "low_battery":
                continue                                   # recharge, then repeat this leg
            if result == "failed":
                if self.wait_for_nav2():
                    continue                               # Nav2 was down: retry without counting
                failures += 1
                self.event(f"leg to {station} failed ({failures}/3)", warn=True)
                if failures < 3:
                    self.spin_for(2.0)
                    continue
                self.mstatus["legs_failed"] += 1
                skipped += 1
                self.event(f"skipping {station}", warn=True)
            else:
                self.mstatus["legs_done"] += 1
                self.set_state("dwelling")
                self.event(f"at {station}")
                self.spin_for(self.dwell)
            failures = 0
            i += 1
        return skipped

    def run(self):
        self.set_state("waiting_for_nav2")
        self.waitUntilNav2Active(localizer=self.localizer)
        if self.default_route:
            if self.default_route not in self.routes:
                raise ValueError(f"default_route '{self.default_route}' not in {list(self.routes)}")
            self.queue.extend([self.default_route] * max(self.loops, 1))
        self.event(f"nav2 active, queue {list(self.queue)}")
        while rclpy.ok():
            if self.battery_low():
                self.recharge()
                continue
            if not self.queue:
                if self.loops == 0 and self.default_route:
                    self.queue.append(self.default_route)
                    continue
                self.set_state("idle", route=None, station=None, leg=None)
                self.spin_for(0.5)
                continue
            route = self.queue.popleft()
            self.event(f"starting route '{route}'")
            skipped = self.run_route(route)
            self.mstatus["loops_done"] += 1
            if skipped == 0:
                self.mstatus["loops_clean"] += 1
                self.event(f"route '{route}' done, all legs reached ({self.mstatus['loops_done']} finished)")
            else:
                self.event(f"route '{route}' finished with {skipped} skipped leg(s)", warn=True)


def main():
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MissionRunner()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
