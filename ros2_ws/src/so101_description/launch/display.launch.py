"""Display the SO-101 URDF in RViz.

By default this launch file only runs robot_state_publisher and RViz.  It
therefore consumes a real /joint_states topic without competing with a hardware
driver.  Set use_gui:=true for a no-hardware interactive visualization.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    package_share = Path(get_package_share_directory("so101_description"))
    model_path = Path(LaunchConfiguration("model").perform(context)).expanduser()
    if not model_path.is_file():
        raise RuntimeError(f"SO-101 URDF does not exist: {model_path}")

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": model_path.read_text()}],
        output="screen",
    )
    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(LaunchConfiguration("use_gui")),
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )
    return [robot_state_publisher, joint_state_publisher_gui, rviz]


def generate_launch_description():
    package_share = Path(get_package_share_directory("so101_description"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model",
                default_value=str(package_share / "urdf" / "so101.urdf"),
                description="URDF to publish. Use the USD converter output here when available.",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=str(package_share / "rviz" / "so101.rviz"),
                description="RViz configuration file.",
            ),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "use_gui",
                default_value="false",
                description="Publish test joint states through joint_state_publisher_gui.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
