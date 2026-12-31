# Project guidance

## Skill routing

Use only the specialist skills needed for the request. Skills in `.agents/skills/<name>/SKILL.md` are discovered by Codex through the project-local Agent Skills directory; each skill's `description` is its activation signal.

- **Research and evidence about published robotics work:** `robotics-literature-researcher`. Ask it to verify the original papers and implementations, then pass the evidence to experiment design.
- **A new training question, ablation, or comparison:** `rl-experiment-designer`. It specifies hypotheses, controls, seeds, budgets, and evaluation; then use `isaaclab-training-rl-agents` for Isaac Lab runner/config/launch mechanics.
- **Failed learning, reward hacking, odd resets, or checkpoint behavior:** `isaaclab-debugging-rl-training`; investigate the environment contract and actual rollout before proposing more training.
- **Gait mechanics, kinematics, contacts, or reward/observation design:** `quadruped-locomotion-specialist`. Inspect this robot's URDF/USD and active task config; never transfer coefficients blindly.
- **Hardware parameter identification, robustness, and deployment planning:** `sim-to-real-specialist`. It may plan/inspect but must not send hardware commands or change motor settings without explicit approval.
- **Isaac Sim startup, rendering, physics, or Kit failures:** `isaac-sim-troubleshooting`. The imported upstream file targets Sim 6; consult its adjacent 4.5 compatibility note first.
- **Reviewing a simulation script/output before delivery:** `isaac-sim-validator`. Use its adjacent Isaac Lab 2.1/RSL-RL profile; its upstream render/checkpoint/hardware assumptions are not universal.

Relationships: literature findings inform experiment hypotheses; experiment design controls training changes; Isaac Lab training carries out supported launches; debugging diagnoses failed runs; locomotion analysis informs task mechanics; sim-to-real work motivates measured parameter identification and randomization. Isaac Sim troubleshooting handles simulator/runtime faults independently. Validation reviews the resulting artifact and never substitutes for behavioral evaluation.

## Local environment and safety

- Installed baseline: Isaac Lab 2.1.0, Isaac Sim 4.5.0, RSL-RL project task. Prefer this checkout's API and command conventions; verify version-sensitive behavior against local source or version-matched docs.
- Do not modify robot implementation, training configuration, rewards, USD, or checkpoints unless the user asks for those changes. Do not launch long training as an incidental validation step.
- Before running simulation code, distinguish static review from execution. Do not execute untrusted scripts or access physical hardware without explicit user authorization.
- Record the exact command, checkpoint, config, seed, and observation/action dimensions when diagnosing results.
