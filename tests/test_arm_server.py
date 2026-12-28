"""The arm server alone, with a stand-in for the controller, in a ROS domain of its own."""

import os
import subprocess
import time
from pathlib import Path

import rclpy
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from cell_interfaces.action import MoveTo
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
          "wrist_2_joint", "wrist_3_joint"]  # fmt: skip


def test_no_move_is_offered_before_everything_is_known():
    """With a clock that still reads 0, a new server took its first move for minutes late."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=78)
    node = rclpy.create_node("stand_in", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    client = ActionClient(node, MoveTo, "/arm/move_to")
    model = node.create_publisher(
        String, "/robot_description", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    joints = node.create_publisher(JointState, "/joint_states", 10)
    clock = node.create_publisher(Clock, "/clock", 10)
    share = Path(get_package_share_directory("cell"))
    urdf = xacro.process_file(share / "urdf/arm.urdf.xacro", mappings={
        "controllers": str(share / "config/controllers.yaml")}).toxml()  # fmt: skip
    server = subprocess.Popen(
        [Path(get_package_prefix("cell")) / "lib/cell/arm_server", "--ros-args", "-p", "use_sim_time:=true"],
        env={**os.environ, "ROS_DOMAIN_ID": "78"})

    def offered(seconds, *publish):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not client.server_is_ready():
            for p in publish:
                p()
            executor.spin_once(timeout_sec=0.05)
        print(f"{time.monotonic() - end + seconds:.1f} s: {'' if client.server_is_ready() else 'not '}offered")
        return client.server_is_ready()

    def tell_joints():
        joints.publish(JointState(name=JOINTS, position=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0]))

    def tell_time():
        now = Clock()
        now.clock.sec = 300
        clock.publish(now)

    try:
        assert not offered(3)
        model.publish(String(data=urdf))
        assert not offered(3, tell_joints, tell_time), "offered without a controller"
        # From here on without /clock for a new process: start it again.
        server.kill()
        server.wait(5)
        ActionServer(node, FollowJointTrajectory,
                     "/joint_trajectory_controller/follow_joint_trajectory", lambda goal: None)  # fmt: skip
        server = subprocess.Popen(server.args, env={**os.environ, "ROS_DOMAIN_ID": "78"})
        assert not offered(10, tell_joints), "offered without a clock"
        assert offered(10, tell_joints, tell_time), "never offered"
    finally:
        server.kill()
        server.wait(5)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
