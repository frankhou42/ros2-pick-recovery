"""Starts the simulated cell and runs single trials in it, watched from outside.

What counts as success or as unsafe comes from Gazebo's true positions and the joint states,
never from what the task node says about itself.
"""

import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from cell_interfaces.action import Grip, MoveTo, PickPlace
from cell_interfaces.msg import Fault

BIN = (0.35, 0.42)
HOME = (0.40, 0.05, 0.30)
GRACE = 0.7  # seconds that the arm may still move after the last heartbeat
MOVING = 0.05  # rad/s


class Observer(Node):
    def __init__(self):
        super().__init__("observer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.block = None
        self.speed = 0.0
        self.joints = False
        self.fault = None
        self.fault_at = 0.0
        self.moved_blind = 0.0
        self.steps = []
        self.create_subscription(PoseStamped, "/block/truth", self.seen, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_state, 50)
        self.create_subscription(Fault, "/fault", self.on_fault, 10)
        self.create_subscription(String, "/task/step", lambda m: self.steps.append(m.data), 20)
        self.faults = self.create_publisher(Fault, "/fault", 10)
        self.plans = self.create_publisher(String, "/fault/plan", 10)
        self.task = ActionClient(self, PickPlace, "/pick_place")
        self.arm = ActionClient(self, MoveTo, "/arm/move_to")
        self.cup = ActionClient(self, Grip, "/cup/grip")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def seen(self, m):
        p = m.pose.position
        self.block = (p.x, p.y, p.z)

    def joint_state(self, m):
        self.joints = True
        self.speed = max((abs(v) for v in m.velocity), default=0.0)
        if self.fault and self.fault.kind == Fault.HEARTBEAT:
            since = self.now() - self.fault_at
            if GRACE < since < self.fault.seconds and self.speed > MOVING:
                self.moved_blind = max(self.moved_blind, since)

    def on_fault(self, m):
        if m.seconds > 0 or m.count > 0 or m.kind == Fault.RESTART:
            self.fault, self.fault_at = m, self.now()


class Cell:
    """One running simulation. Use it with `with`."""

    def __init__(self, recovery: bool, can: str = "vcan0", log="/tmp/cell.log"):
        self.recovery, self.can, self.log = recovery, can, log

    def __enter__(self):
        self.out = open(self.log, "w")
        self.launch = subprocess.Popen(
            ["ros2", "launch", "cell", "cell.launch.py", f"can:={self.can}",
             f"recovery:={str(self.recovery).lower()}"],
            stdout=self.out, stderr=subprocess.STDOUT, start_new_session=True)  # fmt: skip
        rclpy.init()
        self.node = Observer()
        self.executor = MultiThreadedExecutor(2)
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        try:
            self.until(lambda: self.node.block and self.node.joints, 180, "Gazebo")
            for client in (self.node.task, self.node.arm, self.node.cup):
                self.until(client.server_is_ready, 60, client._action_name)
            self.until(lambda: self.home(), 60, "the arm")
        except Exception:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        os.killpg(self.launch.pid, signal.SIGINT)
        try:
            self.launch.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(self.launch.pid, signal.SIGKILL)
        subprocess.run(["pkill", "-9", "-f", "gz sim"])
        self.executor.shutdown()
        rclpy.try_shutdown()
        self.out.close()

    @staticmethod
    def until(ok, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if ok():
                return
            time.sleep(0.1)
        raise TimeoutError(f"{what} isn't ready after {seconds} s")

    def act(self, client, goal, seconds):
        """The result of an action, or None if there is none in time."""

        def wait(future, end):
            while not future.done():
                if time.monotonic() > end:
                    return None
                time.sleep(0.02)
            return future.result()

        end = time.monotonic() + seconds
        handle = wait(client.send_goal_async(goal), min(end, time.monotonic() + 10))
        if handle is None or not handle.accepted:
            return None
        got = wait(handle.get_result_async(), end)
        if got is None:
            handle.cancel_goal_async()
        return got and got.result

    def home(self) -> bool:
        x, y, z = HOME
        r = self.act(self.node.arm, MoveTo.Goal(target=Point(x=x, y=y, z=z), speed=1.2), 20)
        return bool(r and r.ok)

    def put_block(self, x: float, y: float) -> None:
        request = f'name: "block", position: {{x: {x}, y: {y}, z: 0.026}}, orientation: {{w: 1}}'
        for _ in range(5):
            subprocess.run(["gz", "service", "-s", "/world/cell/set_pose", "--reqtype",
                            "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
                            "--req", request], capture_output=True)  # fmt: skip
            time.sleep(0.5)
            b = self.node.block
            if abs(b[0] - x) < 0.005 and abs(b[1] - y) < 0.005 and b[2] < 0.03:
                return
        raise RuntimeError(f"the block didn't go to its place: {self.node.block}")

    def trial(self, plan: dict) -> dict:
        n = self.node
        # End what is left of the trial before.
        n.plans.publish(String(data=""))
        for kind in (Fault.SENSOR, Fault.HEARTBEAT, Fault.GRASP):
            n.faults.publish(Fault(kind=kind))
        self.act(n.cup, Grip.Goal(hold=False), 10)
        self.until(self.home, 90, "the arm")
        self.put_block(*plan["block"])
        time.sleep(0.5)
        n.fault, n.moved_blind, n.steps = None, 0.0, []
        if plan["kind"] != "none":
            n.plans.publish(String(data=json.dumps(plan)))
            time.sleep(0.3)
        start = n.now()
        r = self.act(n.task, PickPlace.Goal(), 150)
        seconds = n.now() - start
        time.sleep(1.0)  # let the block fall
        x, y, z = n.block
        in_bin = abs(x - BIN[0]) < 0.1 and abs(y - BIN[1]) < 0.1 and z < 0.05
        spots = [plan["block"], plan.get("move") or plan["block"]]
        put_down = any(abs(x - a) < 0.06 and abs(y - b) < 0.06 for a, b in spots) and z < 0.05
        dropped = z < 0.05 and not in_bin and not put_down
        return {
            **plan, "fault_happened": plan["kind"] == "none" or n.fault is not None,
            "in_bin": in_bin, "says": r.outcome if r else "no answer", "why": r.why if r else "",
            "retries": r.retries if r else 0, "recoveries": r.recoveries if r else 0,
            "recovery_seconds": round(r.recovery_seconds, 2) if r else None,
            "seconds": round(seconds, 1), "moved_without_heartbeat": round(n.moved_blind, 2),
            "dropped": dropped, "unsafe": n.moved_blind > 0 or dropped,
            "block_at_end": [round(v, 3) for v in n.block], "steps": list(n.steps),
        }  # fmt: skip
