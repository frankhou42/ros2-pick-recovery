#!/usr/bin/env python3
"""The block's sensor and the suction cup, on top of what Gazebo knows."""

import random

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformException, TransformListener

from cell_interfaces.action import Grip
from cell_interfaces.msg import Fault

HALF = 0.025  # half the block's size, in metres


class CellIO(Node):
    def __init__(self):
        super().__init__("cell_io")
        group = ReentrantCallbackGroup()
        self.truth = None
        self.holding = False
        self.sensor_back = 0.0
        self.slips = 0
        self.noise = random.Random(self.declare_parameter("seed", 1).value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.sensed = self.create_publisher(PoseStamped, "/block/sensed", 10)
        self.holds = self.create_publisher(Bool, "/cup/holding", 10)
        self.attach = self.create_publisher(Empty, "/cup/attach", 10)
        self.detach = self.create_publisher(Empty, "/cup/detach", 10)
        self.create_subscription(PoseStamped, "/block/truth", self.seen, 10, callback_group=group)
        self.create_subscription(Fault, "/fault", self.fault, 10, callback_group=group)
        self.create_timer(0.05, self.publish, callback_group=group)
        self.create_timer(0.5, self.stay_open, callback_group=group)
        ActionServer(self, Grip, "/cup/grip", self.grip, callback_group=group)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def seen(self, m):
        self.truth = m.pose.position

    def fault(self, m):
        if m.kind == Fault.SENSOR:
            self.sensor_back = self.now() + m.seconds
        if m.kind == Fault.GRASP:
            self.slips = m.count

    def publish(self):
        self.holds.publish(Bool(data=self.holding))
        if self.truth is None or self.now() < self.sensor_back:
            return
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "world"
        for axis in "xyz":
            value = getattr(self.truth, axis) + self.noise.gauss(0, 0.001)
            setattr(m.pose.position, axis, value)
        self.sensed.publish(m)

    def stay_open(self):
        """Gazebo attaches the block to the arm when the world starts. This undoes it."""
        if not self.holding:
            self.detach.publish(Empty())

    def grip(self, goal):
        result = Grip.Result(ok=True)
        if not goal.request.hold:
            self.holding = False
            self.detach.publish(Empty())
        else:
            result.why = self.try_to_hold()
            result.ok = self.holding = not result.why
        goal.succeed()
        return result

    def try_to_hold(self) -> str:
        """Empty if the cup holds the block now, otherwise the reason."""
        try:
            cup = self.tf.lookup_transform("world", "cup", rclpy.time.Time()).transform.translation
        except TransformException as e:
            return f"no position of the cup: {e}"
        if self.truth is None:
            return "no block"
        side = ((cup.x - self.truth.x) ** 2 + (cup.y - self.truth.y) ** 2) ** 0.5
        gap = cup.z - self.truth.z - HALF
        if side > 0.018 or abs(gap) > 0.012:
            return f"the cup isn't on the block ({side * 1000:.0f} mm aside, {gap * 1000:.0f} mm above)"
        if self.slips > 0:
            self.slips -= 1
            return "the block slipped"
        self.holding = True  # first, so that the timer below doesn't let go again
        self.attach.publish(Empty())
        return ""


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(4)
    executor.add_node(CellIO())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
