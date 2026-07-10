# SO-101 Camera ROS2 Docker

Camera-only ROS2 workspace for running the RealSense cameras used by the original
Franka setup without installing ROS on the host. Robot control and LeRobot
dependencies are intentionally left out for now.

For the local SO-101/LeRobot workflows that use these cameras directly, see the
[arm command reference](docs/SO101_ARM_COMMANDS.md) and
[inference and fine-tuning guide](docs/SO101_FINETUNING.md).

## Build

```bash
docker compose build
```

## Run

Enter the interactive camera container:

```bash
docker compose run --rm camera
```

Launch the default Alice profile from inside the container:

```bash
ros2 launch so101_camera_bringup cameras.launch.py
```

Available profiles:

- `alice`: alice at 640x480x15.

## Useful Checks

In a second terminal:

```bash
docker compose exec camera ros2 topic list
docker compose exec camera ros2 topic hz /alice/color/image_raw
docker compose exec camera ros2 run tf2_ros tf2_echo map alice_link
docker compose exec camera ros2 run tf2_ros tf2_echo map so101_base_link
docker compose exec camera ros2 run tf2_ros tf2_echo so101_base_link so101_ee_link
```

Expected camera topics include:

- `/<camera>/color/image_raw`
- `/<camera>/aligned_depth_to_color/image_raw`
- `/<camera>/color/camera_info`

## Frame Defaults

The original Franka launch files used `fr3_link0` and `fr3_hand_tcp`. This
project now defaults to this TF tree:

- `base_frame:=map`
- `map -> alice_link`
- `map -> so101_base_link`
- `so101_base_link -> so101_ee_link`

Override them with `EXTRA_ROS_ARGS`:

```bash
EXTRA_ROS_ARGS="base_frame:=my_map" docker compose run --rm camera
```

## USB Notes

The Compose service runs with host networking, privileged mode, and
`/dev/bus/usb` mounted so the RealSense driver can access connected cameras from
inside the container.
