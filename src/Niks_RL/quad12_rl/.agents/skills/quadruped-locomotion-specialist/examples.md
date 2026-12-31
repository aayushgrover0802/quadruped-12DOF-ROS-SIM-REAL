# Examples

- A robot turns instead of moving forward: verify body/world command frame and URDF forward axis, inspect target/velocity traces and evaluate a fixed command before changing rewards.
- A policy resets while crouching: enumerate all termination terms and sensor body IDs, log each boolean and root height/contact force over time; do not raise thresholds until the actual trigger is known.
- A foot-clearance reward increases but the robot falls: inspect stance/swing mask, reward units and per-foot traces, then evaluate balance and command tracking separately.
