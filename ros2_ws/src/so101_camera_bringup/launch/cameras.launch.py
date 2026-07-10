from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CAMERA_PROFILES = {
    "alice": {
        "width": 640,
        "height": 480,
        "fps": 15,
        "cameras": [
            {
                "name": "alice",
                "serial_no": "333422304649",
                "white_balance": 3000.0,
                "rgb_exposure": 130,
                "depth_exposure": 14725,
            },
        ],
        "transforms": [
            ("alice", ["-0.3247393466", "0.07343154676", "0.3936900717", "-0.005323279037", "0.3135445112", "0.001352939135", "0.949557619"], "base"),
        ],
    },
}


def _camera_node(camera, width, height, fps):
    profile = f"{width}x{height}x{fps}"
    params = {
        "serial_no": camera["serial_no"],
        "depth_module.profile": profile,
        "rgb_camera.profile": profile,
        "enable_infra": False,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": False,
        "enable_accel": False,
        "rgb_camera.enable_auto_exposure": False,
        "depth_module.enable_auto_exposure": False,
        "rgb_camera.enable_auto_white_balance": False,
        "align_depth.enable": True,
        "depth_width": width,
        "depth_height": height,
        "depth_fps": fps,
        "color_width": width,
        "color_height": height,
        "color_fps": fps,
        "camera_name": camera["name"],
        "publish_tf": True,
    }

    if "white_balance" in camera:
        params["rgb_camera.white_balance"] = camera["white_balance"]
    if "rgb_exposure" in camera:
        params["rgb_camera.exposure"] = camera["rgb_exposure"]
    if "depth_exposure" in camera:
        params["depth_module.exposure"] = camera["depth_exposure"]
    if camera.get("depth_visual_preset") is not None:
        params["depth_module.visual_preset"] = camera["depth_visual_preset"]
    if camera.get("global_time"):
        params["motion_module.global_time_enabled"] = True
        params["depth_module.global_time_enabled"] = True
        params["rgb_camera.global_time_enabled"] = True
    if camera.get("pointcloud"):
        params["pointcloud.enable"] = True

    return Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        name=f"{camera['name']}_camera",
        namespace=camera["name"],
        parameters=[params],
        output="screen",
    )


def _static_transform_node(node_name, transform, parent_frame, child_frame):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"{node_name}_broadcaster",
        arguments=transform + [parent_frame, child_frame],
    )


def _launch_setup(context, *_args, **_kwargs):
    profile_name = LaunchConfiguration("camera_profile").perform(context)
    base_frame = LaunchConfiguration("base_frame").perform(context)

    if profile_name not in CAMERA_PROFILES:
        valid = ", ".join(sorted(CAMERA_PROFILES))
        raise RuntimeError(f"Unknown camera_profile '{profile_name}'. Valid profiles: {valid}")

    profile = CAMERA_PROFILES[profile_name]
    width = profile["width"]
    height = profile["height"]
    fps = profile["fps"]

    nodes = [
        _static_transform_node(
            "so101_base_link",
            ["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "1.0"],
            base_frame,
            "so101_base_link",
        ),
        _static_transform_node(
            "so101_ee_link",
            ["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "1.0"],
            "so101_base_link",
            "so101_ee_link",
        ),
    ]
    nodes.extend(_camera_node(camera, width, height, fps) for camera in profile["cameras"])
    for camera_name, transform, _frame_kind in profile["transforms"]:
        nodes.append(_static_transform_node(f"{camera_name}_link", transform, base_frame, f"{camera_name}_link"))

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_profile",
                default_value="alice",
                description="Camera profile to launch: alice.",
            ),
            DeclareLaunchArgument(
                "base_frame",
                default_value="map",
                description="Root frame for the Alice camera TF tree.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
