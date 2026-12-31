# Isaac Lab 2.1.0 / RSL-RL checks

This project profile supplements the upstream Isaac Sim validator.

1. Record task ID, Isaac Lab/Sim version, runner and checkpoint path.
2. Verify checkpoint loads using the matching RSL-RL runner; compare saved/current observation and action dimensions, joint order, action scale/offset and normalization state.
3. Confirm the play config is understood: noise/corruption, commands, episode duration, reset conditions, and number/device of environments. Do not imply training config and playback config are identical without checking.
4. Evaluate the trained policy at fixed commands and record episode length, base pose/velocity, per-foot contact/clearance, per-term reward and each termination cause. Reward alone is not a pass criterion.
5. Use videos only when requested/useful and when render resources permit. A valid headless state evaluation need not produce an MP4.
6. Make no expensive training run as part of validation. Any simulation execution must be bounded; the upstream validator's Level 3 runs arbitrary script content unsandboxed and needs explicit opt-in.
