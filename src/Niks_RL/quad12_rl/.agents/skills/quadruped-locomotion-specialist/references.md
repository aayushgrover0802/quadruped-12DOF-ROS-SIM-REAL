# References and local sources

- Current robot model source: project URDF under `../..` workspace `urdf/`; generated USD and project task config must be inspected at use time. Do not rely on remembered link or axis naming.
- Isaac Lab 2.1.0 local APIs: `/home/nikunj/IsaacLab/source/isaaclab/isaaclab/envs/mdp`, `assets`, `sensors`, and the task configs in `source/isaaclab_tasks`.
- MuJoCo docs: https://mujoco.readthedocs.io/ — useful dynamics concepts, not evidence that Isaac PhysX has identical behavior.
- Open-source locomotion papers/repositories should be cited with exact versions via `robotics-literature-researcher`.

All numeric robot parameters must be labeled measured, model-derived, or provisional assumption.
