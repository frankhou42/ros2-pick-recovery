"""Plays the recorded bags into the health node alone and checks what it notices.

The bags hold the CAN frames, the sensor's readings and the faults of real runs. If someone
changes the limits or the decoding, these tests show what would have been noticed later or not
at all.
"""

import os
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from cell_interfaces.msg import Fault, Health

BAGS = sorted((Path(__file__).parents[1] / "bags").glob("*/metadata.yaml"))


def gaps(health, name):
    """[from, to] of every stretch in which `name` wasn't ok, after it was ok for the first time."""
    out, was = [], None
    for m in health:
        ok, t = getattr(m, name), m.stamp.sec + m.stamp.nanosec / 1e9
        if was is True and not ok:
            out.append([t, None])
        if was is False and ok and out:
            out[-1][1] = t
        was = ok if was is not None or ok else None
    return out


@pytest.mark.parametrize("bag", [b.parent for b in BAGS], ids=lambda b: b.name)
def test_replay(bag):
    # Apart from the cell of the other tests: its own context and its own domain.
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=77)
    env = {**os.environ, "ROS_DOMAIN_ID": "77"}
    health, faults = [], []
    node = Node("replay", context=context, parameter_overrides=[Parameter("use_sim_time", value=True)])
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    node.create_subscription(Health, "/health", health.append, 100)
    node.create_subscription(Fault, "/fault", faults.append, 10)
    monitor = subprocess.Popen(["ros2", "run", "cell", "health", "--ros-args", "-p",
                                "use_sim_time:=true"], env=env)  # fmt: skip
    try:
        time.sleep(2)
        play = subprocess.Popen(["ros2", "bag", "play", str(bag), "--clock", "200", "--delay", "2"],
                                env=env, stdout=subprocess.DEVNULL)  # fmt: skip
        while play.poll() is None:
            executor.spin_once(timeout_sec=0.05)
    finally:
        subprocess.run(["pkill", "-f", "lib/cell/health.*use_sim_time:=true"])
        monitor.wait(10)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
    assert len(health) > 100
    assert health[-1].bad_frames <= 2
    lost = {Fault.HEARTBEAT: gaps(health, "heartbeat_ok"), Fault.SENSOR: gaps(health, "sensor_ok")}
    real = [f for f in faults if f.seconds > 0]
    assert real or bag.name == "no-fault"
    for kind, found in lost.items():
        expected = [f for f in real if f.kind == kind]
        assert len(found) == len(expected), f"{kind}: noticed {found}"
        for f, (start, end) in zip(expected, found, strict=True):
            began = f.stamp.sec + f.stamp.nanosec / 1e9
            assert 0.2 < start - began < 0.8
            assert end is None or abs(end - (began + f.seconds)) < 0.4
