"""Publish physical SO-101 feedback with the experimental elbow mapping."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    package_share = Path(get_package_share_directory("so101_description"))
    model_path = Path(LaunchConfiguration("model").perform(context)).expanduser()
    if not model_path.is_file():
        raise RuntimeError(f"SO-101 URDF does not exist: {model_path}")

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": model_path.read_text()}],
            output="screen",
        ),
        Node(
            package="so101_description",
            executable="so101_joint_state_publisher_model_space.py",
            parameters=[
                {
                    "driver": "feetech",
                    "port": LaunchConfiguration("port"),
                    "robot_id": LaunchConfiguration("robot_id"),
                    "source_variant": LaunchConfiguration("source_variant"),
                    "calibration_dir": LaunchConfiguration("calibration_dir"),
                    "rate": LaunchConfiguration("rate"),
                    "raw_topic": LaunchConfiguration("raw_topic"),
                    "warn_if_static_seconds": LaunchConfiguration("warn_if_static_seconds"),
                    "gripper_input_min": LaunchConfiguration("gripper_input_min"),
                    "gripper_input_max": LaunchConfiguration("gripper_input_max"),
                }
            ],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            output="screen",
        ),
    ]


def generate_launch_description():
    package_share = Path(get_package_share_directory("so101_description"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model", default_value=str(package_share / "urdf" / "so101.urdf")
            ),
            DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("robot_id", default_value="so101_follower"),
            DeclareLaunchArgument(
                "source_variant",
                default_value="follower",
                choices=["follower", "leader"],
            ),
            DeclareLaunchArgument("calibration_dir", default_value=""),
            DeclareLaunchArgument("rate", default_value="30.0"),
            DeclareLaunchArgument("raw_topic", default_value="/so101/raw_joint_states"),
            DeclareLaunchArgument("warn_if_static_seconds", default_value="5.0"),
            DeclareLaunchArgument("gripper_input_min", default_value="0.0"),
            DeclareLaunchArgument("gripper_input_max", default_value="100.0"),
            DeclareLaunchArgument(
                "rviz_config", default_value=str(package_share / "rviz" / "so101.rviz")
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
