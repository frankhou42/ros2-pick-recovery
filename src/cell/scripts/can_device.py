#!/usr/bin/env python3
"""Plays the arm's device controller: sends joint values and a heartbeat on the CAN bus."""

import socket
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from cell_interfaces.msg import Fault

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
          "wrist_2_joint", "wrist_3_joint"]  # fmt: skip
OPERATIONAL = 5


def frame(can_id: int, data: bytes) -> bytes:
    """Linux's struct can_frame: ID, length, three empty bytes, eight bytes of data."""
    return struct.pack("=IB3x8s", can_id, len(data), data.ljust(8, b"\0"))


def joint_data(position: float, velocity: float, temperature: float) -> bytes:
    def fit(x, bits):
        return max(-(2 ** (bits - 1)), min(2 ** (bits - 1) - 1, round(x)))

    return struct.pack("<ihBB", fit(position * 1e4, 32), fit(velocity * 1e3, 16),
                       max(0, min(255, round(temperature))), 0)  # fmt: skip


class Bus:
    def __init__(self, name: str):
        if name.startswith("udp:"):
            self.to = ("127.0.0.1", int(name[4:]))
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        else:
            self.to = None
            self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.socket.bind((name,))

    def send(self, data: bytes) -> None:
        if self.to:
            self.socket.sendto(data, self.to)
        else:
            self.socket.send(data)


class Device(Node):
    def __init__(self):
        super().__init__("can_device")
        self.bus = Bus(self.declare_parameter("interface", "vcan0").value)
        self.joints = {}
        self.warm = dict.fromkeys(JOINTS, 25.0)
        self.counter = 0
        self.silent_until = 0.0
        self.create_subscription(JointState, "/joint_states", self.state, 10)
        self.create_subscription(Fault, "/fault", self.fault, 10)
        self.create_timer(0.05, self.send_joints)
        self.create_timer(0.1, self.send_heartbeat)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def state(self, m):
        for i, name in enumerate(m.name):
            speed = m.velocity[i] if i < len(m.velocity) else 0.0
            self.joints[name] = (m.position[i], speed)

    def fault(self, m):
        if m.kind == Fault.HEARTBEAT:
            self.silent_until = self.now() + m.seconds

    def send(self, can_id, data):
        if self.now() >= self.silent_until:
            try:
                self.bus.send(frame(can_id, data))
            except OSError as e:  # a full queue, for example; the next frame comes soon
                self.get_logger().warning(f"CAN: {e}", throttle_duration_sec=5.0)

    def send_joints(self):
        for i, name in enumerate(JOINTS):
            if name in self.joints:
                p, v = self.joints[name]
                # A made-up motor: warms up when it moves, cools down to 25 degrees.
                self.warm[name] += 0.05 * abs(v) - 0.002 * (self.warm[name] - 25)
                self.send(0x181 + i, joint_data(p, v, self.warm[name]))

    def send_heartbeat(self):
        self.counter = (self.counter + 1) % 256
        self.send(0x701, bytes([OPERATIONAL, self.counter]))


def main():
    rclpy.init()
    try:
        rclpy.spin(Device())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
