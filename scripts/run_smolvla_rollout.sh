#!/usr/bin/env bash
set -euo pipefail

DURATION="${1:-30}"
TASK="${2:-Pick up the blue toy}"

CONDA_ENV="${CONDA_PREFIX:-/home/zyang1/miniconda3/envs/lerobot}"
export LD_LIBRARY_PATH="$CONDA_ENV/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/home/zyang1/git/lerobot/src:${PYTHONPATH:-}"

POLICY="/home/zyang1/git/lerobot/outputs/train/so101_smolvla_pick/checkpoints/005000/pretrained_model"
PORT="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A054773-if00"
CALIB="/home/zyang1/.cache/huggingface/lerobot/calibration/robots/so_follower"

CAMERAS='{"wrist":{"type":"opencv","index_or_path":"/dev/video9","width":640,"height":480,"fps":15,"warmup_s":5,"fourcc":"MJPG"},"front":{"type":"intelrealsense","serial_number_or_name":"333422304649","width":640,"height":480,"fps":15,"use_rgb":true,"use_depth":false}}'
RENAME='{"observation.images.front":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}'

"$CONDA_ENV/bin/lerobot-rollout" \
  --strategy.type=base \
  --policy.path="$POLICY" \
  --policy.empty_cameras=1 \
  --robot.type=so101_follower \
  --robot.port="$PORT" \
  --robot.id=so101_follower \
  --robot.calibration_dir="$CALIB" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS" \
  --rename_map="$RENAME" \
  --task="$TASK" \
  --fps=15 \
  --duration="$DURATION" \
  --display_data=false
