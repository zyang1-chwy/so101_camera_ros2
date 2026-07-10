# SO-101 inference and fine-tuning

Run the shell setup from [SO101_ARM_COMMANDS.md](SO101_ARM_COMMANDS.md) first.
The examples below assume RGB demonstrations with the two camera keys
`front` and `wrist` at 640×480×15 FPS. Do not deploy a checkpoint until its
expected camera keys, number of views, and depth features match the live setup.

## Choose a first model

| Model | Use it for | Deployment note |
| --- | --- | --- |
| ACT | Best first real-arm baseline; a constrained single task | Fastest and simplest; train from scratch. |
| SmolVLA | Language-conditioned or multi-task behavior | Fine-tune on the SO-101 data; use RTC inference. |
| Pi0.5 | A later experiment with substantial GPU memory | Needs SO-101-compatible feature/action mapping; use RTC and conservative limits. |

The repository survey ([`VLA_SO101_SURVEY.md`](../VLA_SO101_SURVEY.md)) has
more detail. None of these models should be treated as zero-shot controllers
for this arm.

## Fine-tune / train

Set the dataset and task once, replacing the example names as needed.

```bash
export HF_USER=YOUR_HUGGING_FACE_USERNAME
test -n "$HF_USER" && test "$HF_USER" != YOUR_HUGGING_FACE_USERNAME
export DATASET="$HF_USER/so101_pick_blue_toy"
export TASK="Pick up the blue toy"
export DEVICE=cuda
```

### ACT baseline

```bash
lerobot-train \
  --dataset.repo_id="$DATASET" \
  --policy.type=act \
  --policy.device="$DEVICE" \
  --policy.repo_id="$HF_USER/so101_act_pick_blue_toy" \
  --output_dir=outputs/train/so101_act_pick_blue_toy \
  --job_name=so101_act_pick_blue_toy \
  --batch_size=8 \
  --steps=30000 \
  --save_freq=5000 \
  --wandb.enable=true
```

### SmolVLA fine-tune

`--policy.path` loads the pretrained model, so no separate `--policy.type` is
needed. The two unfreeze settings cost more memory but are the intended
full-fine-tuning starting point for a specialized task.

```bash
lerobot-train \
  --dataset.repo_id="$DATASET" \
  --policy.path=lerobot/smolvla_base \
  --policy.device="$DEVICE" \
  --policy.repo_id="$HF_USER/so101_smolvla_pick_blue_toy" \
  --output_dir=outputs/train/so101_smolvla_pick_blue_toy \
  --job_name=so101_smolvla_pick_blue_toy \
  --policy.freeze_vision_encoder=false \
  --policy.train_expert_only=false \
  --batch_size=4 \
  --steps=30000 \
  --policy.scheduler_decay_steps=30000 \
  --save_freq=5000 \
  --wandb.enable=true
```

For a memory-saving SmolVLA adaptation, install the LeRobot PEFT extra and add
`--peft.method_type=LORA --peft.r=64 --peft.lora_alpha=64`; use a learning rate
appropriate for the adapter configuration rather than copying the full-finetune
rate blindly.

### Pi0.5 fine-tune

This is intentionally a separate, advanced path. The base checkpoint's camera
and action schema must be made compatible with this SO-101 dataset; apply a
`--rename_map` when feature names differ, and validate with an unloaded-arm
dry run before the first real rollout.

```bash
lerobot-train \
  --dataset.repo_id="$DATASET" \
  --policy.type=pi05 \
  --policy.pretrained_path=lerobot/pi05_base \
  --policy.device="$DEVICE" \
  --policy.repo_id="$HF_USER/so101_pi05_pick_blue_toy" \
  --output_dir=outputs/train/so101_pi05_pick_blue_toy \
  --job_name=so101_pi05_pick_blue_toy \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=true \
  --policy.freeze_vision_encoder=false \
  --policy.train_expert_only=false \
  --batch_size=1 \
  --steps=30000 \
  --save_freq=5000 \
  --wandb.enable=true
```

## Run inference on the follower

Set `POLICY` to either a Hub model ID or a local checkpoint, for example:

```bash
export POLICY=outputs/train/so101_act_pick_blue_toy/checkpoints/030000/pretrained_model
# or: export POLICY="$HF_USER/so101_act_pick_blue_toy"
```

### ACT rollout

```bash
lerobot-rollout \
  --strategy.type=base \
  --policy.path="$POLICY" \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGB" \
  --task="$TASK" \
  --fps="$FPS" \
  --duration=30 \
  --display_data=true
```

### SmolVLA or Pi0.5 rollout

Use real-time chunking (`rtc`) for slower VLA inference. Begin with a
30-second run and leave `max_relative_target=2` in place. Replace
`$POLICY` with the matching SmolVLA or Pi0.5 checkpoint.

```bash
lerobot-rollout \
  --strategy.type=base \
  --policy.path="$POLICY" \
  --inference.type=rtc \
  --inference.rtc.execution_horizon=10 \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGB" \
  --task="$TASK" \
  --fps="$FPS" \
  --duration=30 \
  --display_data=true
```

The existing wrapper [`scripts/run_smolvla_rollout.sh`](../scripts/run_smolvla_rollout.sh)
is a pinned version of the SmolVLA command. It maps the live `front` and
`wrist` camera keys to a checkpoint expecting `camera1` and `camera2`:

```bash
./scripts/run_smolvla_rollout.sh 30 "Pick up the blue toy"
```

## Match camera keys to the checkpoint

Most policies trained on the RGB demonstration command above need no rename
map: they already expect `observation.images.front` and
`observation.images.wrist`. For a checkpoint that expects `camera1` and
`camera2`, add this to the rollout command:

```bash
--rename_map='{"observation.images.front":"observation.images.camera1","observation.images.wrist":"observation.images.camera2"}'
```

If a checkpoint expects more views, set the number of missing placeholders with
`--policy.empty_cameras=N`. The rename map applies to observation keys only;
it does not adapt incompatible action spaces. RGB-D data additionally exposes
`observation.images.front_depth`, which must exist in the policy's input
features rather than being silently ignored.

## Resume or evaluate

Resume a prior run from its local training config or Hub model repository:

```bash
lerobot-train \
  --config_path=outputs/train/so101_act_pick_blue_toy/checkpoints/030000/pretrained_model/train_config.json \
  --resume=true
```

To collect a rollout evaluation dataset, use the `episodic` rollout strategy
with the same camera configuration and a new dataset name. This keeps policy
rollouts separate from human demonstrations.

```bash
export POLICY="$HF_USER/so101_act_pick_blue_toy"
export EVAL_DATASET="$HF_USER/eval_so101_pick_blue_toy"

lerobot-rollout \
  --strategy.type=episodic \
  --policy.path="$POLICY" \
  --robot.type=so101_follower \
  --robot.port="$FOLLOWER_PORT" \
  --robot.id="$FOLLOWER_ID" \
  --robot.calibration_dir="$FOLLOWER_CALIBRATION_DIR" \
  --robot.max_relative_target=2 \
  --robot.cameras="$CAMERAS_RGB" \
  --dataset.repo_id="$EVAL_DATASET" \
  --dataset.single_task="$TASK" \
  --dataset.fps="$FPS" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=10 \
  --task="$TASK" \
  --display_data=true
```
