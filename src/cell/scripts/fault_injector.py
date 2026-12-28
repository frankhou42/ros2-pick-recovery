#!/usr/bin/env python3
"""Breaks one thing when the task reaches a given step.

    ros2 topic pub -1 /fault/plan std_msgs/msg/String \\
        '{data: "{\\"kind\\": \\"sensor\\", \\"step\\": \\"approach\\", \\"after\\": 0.3, \\"seconds\\": 3}"}'

The plan is JSON: kind (sensor, grasp, restart, heartbeat), step, after (seconds into the
step), seconds, count, and move ([x, y]: somebody moves the block in the meantime).
"""

import json
import subprocess

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from cell_interfaces.msg import Fault


def move_block(x: float, y: float) -> bool:
    request = f'name: "block", position: {{x: {x}, y: {y}, z: 0.026}}, orientation: {{w: 1}}'
    r = subprocess.run(["gz", "service", "-s", "/world/cell/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                       capture_output=True, text=True)  # fmt: skip
    return "true" in r.stdout


class Injector(Node):
    def __init__(self):
        super().__init__("fault_injector")
        self.plan = None
        self.timer = None
        self.out = self.create_publisher(Fault, "/fault", 10)
        self.create_subscription(String, "/fault/plan", self.set_plan, 10)
        self.create_subscription(String, "/task/step", self.step, 20)

    def set_plan(self, m):
        self.plan = json.loads(m.data) if m.data else None

    def step(self, m):
        if not self.plan or m.data != self.plan["step"]:
            return
        plan, self.plan = self.plan, None  # once for each plan
        self.timer = self.create_timer(max(0.001, plan.get("after", 0)), lambda: self.fire(plan))

    def fire(self, plan):
        self.timer.cancel()
        m = Fault(kind=plan["kind"], seconds=float(plan.get("seconds", 0)),
                  count=int(plan.get("count", 0)))  # fmt: skip
        m.stamp = self.get_clock().now().to_msg()
        self.out.publish(m)
        self.get_logger().info(f"fault: {plan}")
        if m.kind == Fault.RESTART:
            subprocess.run(["pkill", "-9", "-f", "lib/cell/arm_server"])
        if plan.get("move"):
            move_block(*plan["move"])


def main():
    rclpy.init()
    try:
        rclpy.spin(Injector())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
