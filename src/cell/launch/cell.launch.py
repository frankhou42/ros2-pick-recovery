"""Starts Gazebo with the arm, the CAN bus, and all nodes of the cell."""

from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory("cell"))
    sim = {"use_sim_time": True}
    model = xacro.process_file(share / "urdf/arm.urdf.xacro", mappings={
        "controllers": str(share / "config/controllers.yaml")}).toxml()  # fmt: skip
    gz = Path(get_package_share_directory("ros_gz_sim")) / "launch/gz_sim.launch.py"
    window = "" if arg("window") == "true" else "-s "

    def cell(program, parameters=None, **more):
        return Node(package="cell", executable=program, output="screen",
                    parameters=[sim, parameters or {}], **more)  # fmt: skip

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz)), launch_arguments={
            "gz_args": f"-r {window}-v 2 {share / 'worlds/cell.sdf'}",
            "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[sim, {"robot_description": model}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "arm"]),
        Node(package="controller_manager", executable="spawner", output="screen", parameters=[sim],
             arguments=["joint_state_broadcaster", "joint_trajectory_controller",
                        "--controller-manager-timeout", "120"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", parameters=[sim], arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/block/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/cup/attach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/cup/detach@std_msgs/msg/Empty]gz.msgs.Empty"],
             remappings=[("/model/block/pose", "/block/truth")]),
        cell("can_bridge", {"interface": arg("can")}),
        cell("can_device.py", {"interface": arg("can")}),
        cell("health"),
        # The arm server comes back by itself after it was killed.
        cell("arm_server", respawn=True, respawn_delay=2.0),
        cell("cell_io.py", {"seed": int(arg("seed"))}),
        cell("task", {"recovery": arg("recovery") == "true"}),
        cell("fault_injector.py"),
        cell("dashboard.py", {"host": arg("dashboard_host")}),
    ]  # fmt: skip


def generate_launch_description():
    return LaunchDescription([
        # Without shared memory: when a process was killed while it held a lock there, the next
        # arm server sometimes hung at its start.
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument("can", default_value="vcan0", description="vcan0, or udp:7700"),
        DeclareLaunchArgument("recovery", default_value="true"),
        DeclareLaunchArgument("window", default_value="false", description="show Gazebo"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("dashboard_host", default_value="127.0.0.1"),
        OpaqueFunction(function=nodes),
    ])  # fmt: skip
