# SO-101 arm command reference

This is the day-to-day reference for the local SO-101 setup: one follower arm,
one leader arm, a wrist USB camera, and the Alice RealSense front camera. It
uses the local LeRobot checkout at `/home/zyang1/git/lerobot`.

> Safety: keep the emergency stop / power switch reachable. Start with the arm
> clear of objects, use a short duration for a new policy, and stop immediately
> if a joint moves unexpectedly. A policy must use the same camera layout and
> observation keys that it saw during training.

## One-time shell setup

Run this in every new terminal before a LeRobot command. The leader port is the
only setup-specific value not known by this repository; find it with
`lerobot-find-port` and replace the placeholder.

```bash
source /home/zyang1/miniconda3/bin/activate lerobot

export LEROBOT_ROOT=/home/zyang1/git/lerobot
export LEROBOT_ENV=/home/zyang1/miniconda3/envs/lerobot
export PYTHONPATH="$LEROBOT_ROOT/src:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$LEROBOT_ENV/lib:${LD_LIBRARY_PATH:-}"

export FOLLOWER_PORT=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A054773-if00
export LEADER_PORT=/dev/serial/by-id/REPLACE_WITH_LEADER
export FOLLOWER_ID=so101_follower
export LEADER_ID=so101_leader
export FOLLOWER_CALIBRATION_DIR="$HOME/.cache/huggingface/lerobot/calibration/robots/so_follower"
export LEADER_CALIBRATION_DIR="$HOME/.cache/huggingface/lerobot/calibration/teleoperators/so_leader"

export WRIST_CAMERA=/dev/video9
export FRONT_REALSENSE_SERIAL=333422304649
export FPS=15

# RGB-only: wrist OpenCV + Alice RealSense color.
export CAMERAS_RGB='{"wrist":{"type":"opencv","index_or_path":"'"$WRIST_CAMERA"'","width":640,"height":480,"fps":'"$FPS"',"warmup_s":5,"fourcc":"MJPG"},"front":{"type":"intelrealsense","serial_number_or_name":"'"$FRONT_REALSENSE_SERIAL"'","width":640,"height":480,"fps":'"$FPS"',"use_rgb":true,"use_depth":false}}'

# RGB-D: same cameras, plus Alice depth. The dataset key is front_depth.
export CAMERAS_RGBD='{"wrist":{"type":"opencv","index_or_path":"'"$WRIST_CAMERA"'","width":640,"height":480,"fps":'"$FPS"',"warmup_s":5,"fourcc":"MJPG"},"front":{"type":"intelrealsense","serial_number_or_name":"'"$FRONT_REALSENSE_SERIAL"'","width":640,"height":480,"fps":'"$FPS"',"use_rgb":true,"use_depth":true}}'
```

The fixed follower port, wrist camera (`/dev/video9`), and front-camera serial
are the values used by [`scripts/run_smolvla_rollout.sh`](../scripts/run_smolvla_rollout.sh).
If USB device numbering changes, use `/dev/serial/by-id/...` for arms and update
the camera variables above rather than changing every command.

## Discover ports and set up motors

Run these only when bringing up new hardware or when a USB path changes.

```bash
lerobot-find-port

# One time per arm: assigns motor IDs and baud rate.
lerobot-setup-motors --robot.type=so101_follower --robot.port="$FOLLOWER_PORT"
lerobot-setup-motors --teleop.type=so101_leader --teleop.port="$LEADER_PORT"
```

## Calibrate follower and leader

Recalibrate after changing motor IDs, replacing a motor, or when joint limits
are wrong. Centre the arm before pressing Enter, then move each joint smoothly
through its usable range. Keep the IDs unchanged in all later commands: they
select the stored calibration.

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR"

lerobot-calibrate \
  --teleop.type=so101_leader \
  --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" \
  --teleop.calibration_dir="$LEADER_CALIBRATION_DIR"
```

## Teleoperate without recording

Use this as the first movement and camera check after calibration. The follower
has a conservative relative-target limit matching the rollout wrapper.

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGB" \
  --teleop.type=so101_leader \
  --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" \
  --teleop.calibration_dir="$LEADER_CALIBRATION_DIR" \
  --fps="$FPS" \
  --display_data=true
```

## Collect RGB demonstrations

Set `HF_USER` to your Hugging Face username (not necessarily your GitHub
username), then choose a clear task name. Do not rely on `hf auth whoami` in
this command: it makes a network request, and a failed lookup can leave the
username empty. The guard below prevents an empty username from turning the
dataset name into a root-level path such as `/so101_pick_blue_toy`.
While recording: **Right Arrow** saves the episode, **Left Arrow** discards and
re-records it, and **Escape** ends the session. Inspect the dataset before
training.

```bash
export HF_USER=YOUR_HUGGING_FACE_USERNAME
test -n "$HF_USER" && test "$HF_USER" != YOUR_HUGGING_FACE_USERNAME
export DATASET="$HF_USER/so101_pick_blue_toy"
export TASK="Pick up the blue toy"

lerobot-record \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGB" \
  --teleop.type=so101_leader \
  --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" \
  --teleop.calibration_dir="$LEADER_CALIBRATION_DIR" \
  --dataset.repo_id="$DATASET" \
  --dataset.single_task="$TASK" \
  --dataset.fps="$FPS" \
  --dataset.num_episodes=50 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=10 \
  --dataset.streaming_encoding=true \
  --display_data=true
```

## Collect RGB-D demonstrations

This changes only the RealSense configuration. LeRobot records the added depth
stream as `observation.images.front_depth` (the raw input is `uint16`
millimetres); it is not interchangeable with an RGB-only dataset. Use this
dataset only with a policy configuration that has a matching depth feature.

```bash
export DATASET="$HF_USER/so101_pick_blue_toy_rgbd"
test -n "$HF_USER" && test "${DATASET#/}" = "$DATASET"

lerobot-record \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGBD" \
  --teleop.type=so101_leader \
  --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" \
  --teleop.calibration_dir="$LEADER_CALIBRATION_DIR" \
  --dataset.repo_id="$DATASET" \
  --dataset.single_task="$TASK" \
  --dataset.fps="$FPS" \
  --dataset.num_episodes=50 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=10 \
  --dataset.streaming_encoding=true \
  --dataset.depth_encoder.depth_min=0.01 \
  --dataset.depth_encoder.depth_max=2.0 \
  --dataset.depth_encoder.use_log=true \
  --display_data=true
```

The `0.01`–`2.0` m depth range is a practical tabletop starting point, not a
camera calibration. Widen it if objects routinely fall outside that range.

## Run camera ROS 2 separately

LeRobot reads the cameras directly for teleoperation, recording, and rollout.
Use this container only when ROS 2 camera topics or TF are also needed.

```bash
docker compose build
docker compose run --rm camera

# Inside the container:
ros2 launch so101_camera_bringup cameras.launch.py
```

In a second terminal, useful checks are:

```bash
docker compose exec camera ros2 topic hz /alice/color/image_raw
docker compose exec camera ros2 run tf2_ros tf2_echo map alice_link
```

For model training and rollout recipes, see
[SO101_FINETUNING.md](SO101_FINETUNING.md).
