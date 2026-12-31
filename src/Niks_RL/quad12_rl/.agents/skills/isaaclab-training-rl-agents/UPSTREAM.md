# Upstream provenance and local compatibility

- Source: https://github.com/isaac-sim/IsaacLab/tree/19dd25953fe35d63c8a98fab34f2acef639cb3b9/skills/user/train-rl-agents
- Repository commit: `19dd25953fe35d63c8a98fab34f2acef639cb3b9` (IsaacLab `main`, fetched 2026-12-21).
- Installed project baseline: Isaac Lab 2.1.0, checkout commit `21f7136325136ca3f6ca4e0a8125edffe5c24f7e`.
- This skill did not exist at the installed `v2.1.0` tag and its current upstream text recommends newer `uv run isaaclab train/play` interfaces. For this project use the established 2.1.0 `isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/{train,play}.py ...` workflow and inspect this checkout's arguments/configs. Preserve upstream intent; do not transplant newer CLI flags.
- Upstream metadata marks this skill experimental and attributes ownership to Isaac Lab maintainers.
