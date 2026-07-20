"""Launch RViz with an animated, no-hardware SO-101 joint-state publisher."""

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
            executable="so101_joint_state_publisher.py",
            parameters=[{"driver": "demo", "rate": LaunchConfiguration("rate")}],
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
            DeclareLaunchArgument("rate", default_value="30.0"),
            DeclareLaunchArgument(
                "rviz_config", default_value=str(package_share / "rviz" / "so101.rviz")
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
