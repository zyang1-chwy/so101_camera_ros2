# SO-101 arm command cheat sheet

The leader is `/dev/ttyACM0`; the follower is `/dev/ttyACM1`.

```bash
source /home/zyang1/miniconda3/bin/activate lerobot

export LEADER_PORT=/dev/ttyACM0
export FOLLOWER_PORT=/dev/ttyACM1
export LEADER_ID=so101_leader
export FOLLOWER_ID=so101_follower
export FOLLOWER_CALIBRATION_DIR="$HOME/.cache/huggingface/lerobot/calibration/robots/so_follower"
export LEADER_CALIBRATION_DIR="$HOME/.cache/huggingface/lerobot/calibration/teleoperators/so_leader"
```

## Calibrate

```bash
lerobot-calibrate \
  --robot.type=so101_follower --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR"

lerobot-calibrate \
  --teleop.type=so101_leader --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" --teleop.calibration_dir="$LEADER_CALIBRATION_DIR"
```

## Teleoperate

```bash
lerobot-teleoperate \
  --robot.type=so101_follower --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --teleop.type=so101_leader --teleop.port="$LEADER_PORT" \
  --teleop.id="$LEADER_ID" --teleop.calibration_dir="$LEADER_CALIBRATION_DIR" \
  --robot.cameras="$CAMERAS_RGB" --fps=15 --display_data=true
```

## SmolVLA rollout

The wrapper uses the follower port `/dev/ttyACM1`.

```bash
./scripts/run_smolvla_rollout.sh 30 "Pick up the blue toy"
```

See [docs/SO101_ARM_COMMANDS.md](docs/SO101_ARM_COMMANDS.md) for camera setup,
RGB/RGB-D recording, and data-collection commands. See
[docs/SO101_FINETUNING.md](docs/SO101_FINETUNING.md) for model training and
inference.
