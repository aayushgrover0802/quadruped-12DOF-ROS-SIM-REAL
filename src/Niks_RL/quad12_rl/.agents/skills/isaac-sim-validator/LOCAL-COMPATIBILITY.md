# Local validation profile: Isaac Lab 2.1.0 / Isaac Sim 4.5.0 / RSL-RL

The upstream skill is pinned to IsaacSim commit `7c206f75bdadd9e05fc457f19863ca4c3f0cb693` (main, fetched 2026-12-21; 6.1.0-era content). It is preserved with `scripts/validate_sim.sh` and references. This profile scopes the checks for this project; it does not alter upstream files.

## Adaptation rules

- Treat its default runtime/render checks as heuristics. A headless RL policy evaluation can be valid without a rendered image, DomeLight/DistantLight, RTX mode, or a high-resolution render. Validate render requirements only when the deliverable includes a render.
- Do not enforce fixed checkpoint extensions, minimum file sizes, or framework assumptions. This project uses Isaac Lab 2.1.0 with RSL-RL and `.pt` checkpoints; verify compatibility using the active runner/config, dimensions and successful load, not a universal filename rule.
- Do not use hardware/VRAM percentage thresholds as pass/fail gates. Report actual device, free memory, OOM and requested workload. The host currently has a 4 GB RTX 3050; this is context only.
- A static validator cannot establish that a quadruped walks. RL acceptance requires task metrics plus visual/state rollout: command tracking, episode length, termination causes, body orientation/height, foot contacts/clearance, effort/saturation, and held-out commands/seeds.
- Inspect the validator shell script before invoking. Its execution level runs user Python with the caller's privileges. Static checks are preferred; runtime execution requires explicit user authorization and a bounded, trusted command. Never launch training as validation.
- Paths under `/home/nikunj` can be acceptable in this local workstation project. Flag portability as a review note rather than rejecting local-only work automatically. Parameterize paths when portability is a stated goal.
- Do not treat stale warnings, shader first-run compilation, asset network access, or deprecated APIs as equal severity; trace to the actual failure and installed 4.5 API.

Suggested result statuses: **pass**, **pass with scoped caveat**, **fail**, or **not evaluated**. State which level was run and what it cannot prove.
