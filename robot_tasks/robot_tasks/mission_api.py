"""Mission HTTP API (stub). NOT launched by default (tasks.launch.py api:=true, or run it directly).

    ros2 run robot_tasks mission_api --ros-args -p stations_file:=<stations.yaml> [-p port:=8000]

  POST /missions  {"route": "pickup_drop"}   queue a named route  -> std_msgs/String on /mission_request
  GET  /status                              latest /mission_status from mission_runner (JSON)
  GET  /routes                              routes and stations from stations.yaml

Needs FastAPI + uvicorn (not ROS packages): sudo apt install python3-fastapi python3-uvicorn
(or pip install fastapi uvicorn). Binds to 127.0.0.1 by default; there is no authentication.
"""
import json
import signal
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
import yaml


class MissionBridge(Node):
    def __init__(self):
        super().__init__("mission_api")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = int(self.declare_parameter("port", 8000).value)
        with open(self.declare_parameter("stations_file", "").value) as f:
            cfg = yaml.safe_load(f)
        self.routes = cfg["routes"]
        self.stations = cfg["stations"]
        self.latest = None
        self.pub = self.create_publisher(String, "/mission_request", 10)
        self.create_subscription(String, "/mission_status", self.on_status, 10)

    def on_status(self, msg):
        try:
            self.latest = json.loads(msg.data)
        except json.JSONDecodeError:
            self.latest = {"raw": msg.data}

    def request(self, route):
        self.pub.publish(String(data=route))


def build_app(bridge):
    try:
        from fastapi import FastAPI, HTTPException
        from pydantic import BaseModel
    except ImportError as e:
        raise SystemExit("mission_api needs FastAPI: sudo apt install python3-fastapi python3-uvicorn") from e

    app = FastAPI(title="AMR mission API", version="0.1.0")

    class Mission(BaseModel):
        route: str

    @app.post("/missions", status_code=202)
    def post_mission(m: Mission):
        if m.route not in bridge.routes:
            raise HTTPException(status_code=404, detail=f"unknown route '{m.route}', known: {list(bridge.routes)}")
        bridge.request(m.route)
        return {"queued": m.route, "legs": bridge.routes[m.route]}

    @app.get("/status")
    def get_status():
        if bridge.latest is None:
            raise HTTPException(status_code=503, detail="no /mission_status received yet (is mission_runner running?)")
        return bridge.latest

    @app.get("/routes")
    def get_routes():
        return {"routes": bridge.routes, "stations": list(bridge.stations)}

    return app


def main():
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    bridge = MissionBridge()
    app = build_app(bridge)
    try:
        import uvicorn
    except ImportError as e:
        raise SystemExit("mission_api needs uvicorn: sudo apt install python3-uvicorn") from e

    stop = threading.Event()

    def spin():
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(bridge, timeout_sec=0.1)

    t = threading.Thread(target=spin, daemon=True)
    t.start()
    try:
        uvicorn.run(app, host=bridge.host, port=bridge.port, log_level="info")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop.set()
        t.join(timeout=1.0)
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
