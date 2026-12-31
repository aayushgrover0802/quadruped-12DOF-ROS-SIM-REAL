---
name: rl-experiment-designer
description: Design reproducible, controlled reinforcement-learning experiments, ablations, hyperparameter studies, seed comparisons, curricula, and domain-randomization tests. Activate when changing or comparing RL configs, interpreting TensorBoard curves, planning training budgets, or deciding whether a locomotion policy improved.
---

# RL experiment designer

## Required record

Maintain one record per experiment with: ID; research question; falsifiable hypothesis; configuration changes; random seeds; software versions/Git commit; training budget; evaluation methodology; results; interpretation; conclusion; next experiment. Preserve prior configs/checkpoints and link exact paths. Never overwrite the only reproducible record.

## Design workflow

1. Establish baseline and task contract: action meaning/scale/rate, observation order/normalization/noise, commands, rewards, termination/reset, simulator and physics settings, runner and checkpoint.
2. State the hypothesized causal mechanism and a primary metric before modifying anything.
3. Change one major factor at a time. If interactions require multiple changes, label the run exploratory and do not attribute causality.
4. For ablations, define baseline plus one-term/one-group removal or controlled weight change; keep seeds, total samples, curriculum, and evaluation fixed.
5. For PPO studies, vary learning rate, entropy, gamma, GAE lambda, clip, network, rollout length, minibatches/epochs and batch size systematically. Check optimizer/update counts and samples, not only nominal iterations.
6. Use multiple seeds when feasible. Report each seed, mean and spread; provide confidence intervals only when their assumptions and sample count support them. Label single-seed results as preliminary.
7. Evaluate policies on fixed held-out commands and seeds, deterministic and stochastic modes as appropriate. Measure velocity tracking, survival, falls/resets, gait/contact, body stability, energy/effort and terrain generalization. Reward alone is not success.
8. Read TensorBoard curves jointly: episode length, per-term rewards, termination causes, value/policy losses, entropy, KL, action statistics, and measured task metrics. Investigate scaling and reward hacking.
9. Select checkpoints by held-out behavior and task metrics; keep training and evaluation environments/configs distinct and documented.
10. Route launch mechanics to `isaaclab-training-rl-agents`; route failed learning to `isaaclab-debugging-rl-training`; consult literature for candidate methods.

## Factor families

Reward terms/weights, observations and corruption, action representation/scaling, policy architecture, PPO hyperparameters, command curriculum, terrain curriculum, physical/dynamics randomization, sensor/latency randomization. Prefer staged studies with a predeclared primary metric and bounded compute budget.

See `references.md`, `examples.md`, and `evaluations.md`.
