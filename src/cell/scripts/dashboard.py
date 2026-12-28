#!/usr/bin/env python3
"""A web page with the live state of the cell: http://127.0.0.1:8090"""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from cell_interfaces.msg import Fault, Health

PAGE = Path(get_package_share_directory("cell")) / "web" / "index.html"


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        self.state = {"health": None, "step": "", "holding": False, "events": []}
        self.health_at = 0.0
        self.was = {}
        self.lock = threading.Lock()
        self.create_subscription(Health, "/health", self.health, 10)
        self.create_subscription(String, "/task/step", self.step, 20)
        self.create_subscription(Bool, "/cup/holding", self.holding, 10)
        self.create_subscription(Fault, "/fault", self.fault, 10)

    def event(self, text):
        seconds = self.get_clock().now().nanoseconds / 1e9
        self.state["events"] = [{"at": round(seconds, 1), "text": text}, *self.state["events"]][:30]

    def health(self, m):
        with self.lock:
            for name, ok in (("heartbeat", m.heartbeat_ok), ("sensor", m.sensor_ok)):
                if self.was.get(name, ok) != ok:
                    self.event(f"{name} {'is back' if ok else 'lost'}")
                self.was[name] = ok
            self.health_at = time.monotonic()
            self.state["health"] = {
                "heartbeat_ok": m.heartbeat_ok, "heartbeat_age": round(m.heartbeat_age, 2),
                "sensor_ok": m.sensor_ok, "sensor_age": round(m.sensor_age, 2),
                "state": m.device_state, "frames": m.frames, "bad_frames": m.bad_frames,
                "position": [round(x, 3) for x in m.position],
                "velocity": [round(x, 3) for x in m.velocity],
                "temperature": list(m.temperature),
            }  # fmt: skip

    def step(self, m):
        with self.lock:
            self.state["step"] = m.data
            self.event(f"step: {m.data}")

    def holding(self, m):
        with self.lock:
            self.state["holding"] = m.data

    def fault(self, m):
        with self.lock:
            self.event(f"fault injected: {m.kind}")

    def read(self) -> str:
        with self.lock:
            # Old values must not look alive when the health node itself is gone.
            fresh = time.monotonic() - self.health_at < 1
            return json.dumps({**self.state, "fresh": fresh})


class Handler(BaseHTTPRequestHandler):
    node: Dashboard

    def do_GET(self):
        if self.path == "/":
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/live":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while rclpy.ok():
                    self.wfile.write(f"data: {self.node.read()}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(0.2)
            except OSError:
                pass  # the page was closed
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


def main():
    rclpy.init()
    node = Dashboard()
    Handler.node = node
    host = node.declare_parameter("host", "127.0.0.1").value
    server = ThreadingHTTPServer((host, node.declare_parameter("port", 8090).value), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
