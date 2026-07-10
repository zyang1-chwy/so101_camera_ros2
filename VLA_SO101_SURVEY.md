# VLA Support Survey for SO101

Date: 2026-07-08

## Summary

For real SO101 hardware, the most practical Vision-Language-Action path is currently
LeRobot plus a model fine-tuned on SO101 data. The strongest starting point is
SmolVLA because LeRobot documents a direct `so101_follower` rollout path for a
fine-tuned SmolVLA policy. Pi0.5 and other larger VLAs can be adapted, but they
are not plug-and-play zero-shot SO101 controllers.

## Support Levels

| Model | SO101 status | Zero-shot on SO101? | Notes |
| --- | --- | --- | --- |
| SmolVLA | Best official LeRobot path | No | LeRobot shows SO101 rollout with a fine-tuned model. Good first VLA choice. |
| Pi0.5 / Pi05 | Demonstrated via fine-tuning; large VLA | No | Base checkpoint uses a padded action schema and is not native SO101 6-D. |
| Pi0 | Adaptable through LeRobot/OpenPI-style stack | No | Needs SO101-compatible feature/action schema or wrapper. |
| Pi0-FAST | Adaptable | No | Faster Pi0 variant, still needs SO101 action and observation mapping. |
| Wall-X / WALL-OSS | Demonstrated in SO101 benchmark | No | Promising, but likely more integration work than SmolVLA. |
| ACT | Strong SO101 baseline, not a VLA | N/A | Useful imitation-learning baseline before trying larger VLAs. |
| OpenVLA | Possible with custom adapter | No | No direct native SO101/LeRobot path found; would need fine-tuning and action adapter. |
| GR00T, X-VLA, MolmoAct2, VLA-JEPA, EO-1, LingBot-VA, FastWAM | LeRobot policy ecosystem support, not SO101-specific | No | Need dataset, feature mapping, action mapping, and often heavy compute. |

## Practical Recommendation

1. Train and evaluate ACT on the SO101 dataset as a baseline.
2. Fine-tune SmolVLA on the same SO101 dataset.
3. Try Pi0.5 only after the data and task setup are proven, because Pi0.5 needs
   more compute and stricter feature/action compatibility.
4. Treat zero-shot VLA rollout on the physical SO101 as unsafe unless an adapter,
   action clipping, rate limiting, and dry-run validation are in place.

## Notes From AIDA

The AIDA IsaacLab code does not make `lerobot/pi05_base` natively SO101-compatible.
It wraps the Pi model and adapts inputs and outputs:

- maps camera observations to Pi-style keys such as `observation.images.base_0_rgb`
  and `observation.images.left_wrist_0_rgb`
- maps simulator joint state to `observation.state`
- postprocesses the model action
- crops the model output to the first six SO101 motor commands
- clips/converts those commands for the simulator

This is reasonable in simulation, but should not be used directly on real hardware
without a dry-run mode and conservative safety limits.

## Sources

- LeRobot documentation: https://huggingface.co/docs/lerobot/index
- SO101 documentation: https://huggingface.co/docs/lerobot/so101
- SmolVLA documentation: https://huggingface.co/docs/lerobot/smolvla
- Pi0.5 documentation: https://huggingface.co/docs/lerobot/pi05
- Policy deployment documentation: https://huggingface.co/docs/lerobot/inference
- SO101 VLA benchmark: https://arxiv.org/abs/2606.08881
