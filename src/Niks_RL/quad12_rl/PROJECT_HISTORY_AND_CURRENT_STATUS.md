# Quad12 RL Project: History, Decisions, Mistakes, and Current Status

**Snapshot date:** 2026-12-22 (workspace and conversation update)

> **Current-status precedence:** The dated update in Section 13 supersedes older “current” values and next-step proposals in Sections 5, 6, 10, and 11. Those sections preserve historical experiment context; several config values there are no longer current.

This document records the project history available in the conversation and current workspace. It distinguishes measured facts from hypotheses. Some early GUI steps were described in chat but were not saved as terminal logs, so exact dates and every click cannot be reconstructed. The saved configurations and TensorBoard files are the authority for the three recent training runs.

## 1. Project goal

Build a quadruped robot (“the dog”) from the existing 12-joint URDF/USD and use reinforcement learning in Isaac Lab to make it walk. The intended first locomotion goal is forward motion at about **0.2 m/s**. In the current task, the robot is oriented so its configured forward command is **positive base-frame Y**. The project is not yet at sim-to-real deployment; it is still trying to produce a stable walking policy in simulation.

The intended learning setup is:

- Isaac Sim provides the simulated robot, ground, contacts, and physics.
- Isaac Lab defines a task: robot model, observations, actions, rewards, commands, and episode endings.
- RSL-RL runs PPO to train a neural network policy.
- The policy observes the state and outputs 12 joint-position offsets every 0.02 seconds.

The current policy is a learned controller. It is not Spot’s pretrained policy. Spot’s reward functions and task configuration were reused as references and starting points, but this does not make the Quad12 task equivalent to Spot’s task.

## 2. Machine and software context

The user’s laptop is an HP Victus with an AMD Ryzen 5 5600H, an NVIDIA RTX 3050 Laptop GPU with 4 GB VRAM, integrated AMD graphics, Ubuntu 22.04, and NVIDIA driver 580.178.04 (as printed in the pasted simulator output).

The local environment identified in project guidance is:

- Isaac Lab 2.1.0
- Isaac Sim 4.5.0
- RSL-RL for the custom project task
- Project checkout: `~/new_quad_ws/quad12_rl`
- Isaac Lab checkout: `~/IsaacLab`

The user explicitly asked that no laptop system configuration be changed. No driver or system-level changes were made as part of this RL work.

The laptop has had GPU-memory failures when running a rendered PhysX simulation. One earlier GUI launch produced PhysX CUDA allocation errors and then a corrupted-scene exception. Running headless avoided that startup failure. Later training with 16 environments on `cuda:0` completed. Playback with `--device cpu` has also initialized and run; CPU physics does not mean the visible renderer uses no GPU.

## 3. Robot asset and Isaac Sim setup history

### 3.1 URDF to USD

The robot source model is:

- URDF: `~/new_quad_ws/urdf/Quad_with_payload.urdf`
- Main converted simulation asset: `~/new_quad_ws/isaac/Quad_RL_test.usd`
- A related USD is also present at `~/new_quad_ws/urdf/Quad_with_payload/Quad_with_payload.usd`.

The USD was generated from the URDF with Isaac Lab’s `convert_urdf.py`, including position joint targets and nominal drive values. The USD is the simulator-ready representation being loaded by the task; it is normal for Isaac Lab to use a USD converted from the URDF. The URDF remains the mechanical source description.

The conversion command discussed and used was equivalent to:

```bash
cd ~/IsaacLab
./isaaclab.sh -p scripts/tools/convert_urdf.py \
  /home/nikunj/new_quad_ws/urdf/Quad_with_payload.urdf \
  /home/nikunj/new_quad_ws/isaac/Quad_RL_test.usd \
  --device cpu \
  --joint-target-type position \
  --joint-stiffness 25 \
  --joint-damping 1
```

### 3.2 Stage and ground-plane confusion

The first imported USD had a robot root/default prim named `QuadURDFcad4_0`. The user initially added a ground plane while that robot was the active/default prim. The plane appeared visually but its property path showed `/QuadURDFcad4_0/GroundPlane`, meaning it was a child of the robot prim. This caused confusion about why there was no separate top-level “World” row and why the ground did not show as expected in the stage tree.

The eventual GUI workflow was to create/use a stage with a `World` root, put `GroundPlane` under `World`, and put the imported dog under `World` as a separate prim (shown as `World/Quad_RL_test`). This resolved the scene organization confusion. There was also an initial concern that the robot spawned a few centimetres above the plane; later the ground and robot loaded together in the custom task.

### 3.3 Joint drives and motor-value assumptions

The converter’s position-drive setup was used to keep the zero-angle pose standing in Sim. Stiffness and damping values looked numerically different in the USD properties panel; values were shown in simulator units (the screenshot included values around 0.43633 and 0.01745 in the selected drive panel). Earlier explanations that treated the UI numbers as a straightforward degree/radian conversion were too casual and should not be treated as a confirmed unit conversion.

The initial Isaac Lab task set:

- `stiffness=25.0`
- `damping=1.0`
- `effort_limit_sim=0.98`
- `velocity_limit_sim=10.0`

These are provisional **simulation actuator parameters**, not verified ST3215 motor firmware PID values. No reliable direct mapping from ST3215 onboard PID registers to Isaac Sim PD stiffness/damping has been established. There has been no verified hardware calibration or motor torque-speed identification. The user asked about conversion from the motor’s PID values; the correct conclusion is that those values cannot simply be copied into Isaac Sim without matching units, control loop, gearing, load, and actuator dynamics.

On 2026-12-21, the task configuration was changed to a provisional 12 V ST3215-inspired set: stiffness 12, damping 0.6, effort limit 2.35, and velocity limit 4.7 rad/s. These are a diagnostic hypothesis, not calibrated equivalents. The 2.35 N·m figure is 80% of the listed 12 V stall torque and relates to an overload protection threshold after a duration; it should not be treated as an indefinitely sustainable torque. The vendor lists a rated load of 10 kg·cm (about 0.98 N·m) separately from stall torque. No training or policy evaluation has yet verified whether this configuration improves locomotion.

## 4. First Isaac Lab task and task registration

The custom package is `quad12_rl`, with task ID:

```text
Template-Quad12-Rl-v0
```

The project-local registration is in `source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/__init__.py`. The project’s local scripts import `quad12_rl.tasks` so Gym registers the custom task.

### 4.1 Contact sensor initialization failure

The first `zero_agent.py` launch failed with:

```text
Sensor ... could not find any bodies with contact reporter API.
Make sure to enable 'activate_contact_sensors' in the corresponding asset spawn configuration.
```

The USD asset spawn configuration was updated to activate contact sensors. The simulation then initialized and the zero-action agent ran. The trailing `_contact_physx_view` error was a follow-on failure after sensor initialization had already failed; it was not a separate root cause.

### 4.2 What the task represents

The task currently has:

- 12 position-target actions.
- 48 policy observations.
- 16 parallel environments for training by default.
- A flat plane and foot/body contact sensor.
- Starting root height `z=0.157 m` and all 12 default joint positions equal to zero.
- Position action scale `0.2`, with default joint-position offset enabled. Thus `target = default_joint_position + 0.2 * action`.
- Physics `dt=0.002 s`, decimation `10`, so one policy action is held over 10 physics steps and policy period is `0.02 s` (50 Hz).
- Episode horizon `10 s`, nominally 500 policy steps if the robot does not terminate early.
- Current base-frame command range: X fixed at 0, Y uniformly 0.4–0.6 m/s, yaw fixed at 0. The robot faces +Y in the scene, so this is the intended forward direction.

The 48 observations are base linear velocity (3), base angular velocity (3), projected gravity (3), velocity command (3), relative joint position (12), relative joint velocity (12), and previous action (12). The RSL-RL actor is an MLP with hidden sizes `[256, 128]`; the output dimension is 12.

The standing check using zero actions reported root height about `0.157 m` at 9 seconds and zero target/actual error for all joints. This confirms that the zero-offset pose can remain upright in that check. It does **not** prove that the actuator model is accurate for walking loads or that arbitrary learned joint targets are stable.

## 5. Training and playback history

### 5.1 Early training attempts

The task first trained with a zero-agent check, then a PPO policy. Initial playbacks mostly showed the dog standing/wobbling or collapsing into the ground and resetting. The user correctly noticed that seeing a reset loop is not evidence of successful walking.

The first task used or adapted Spot locomotion reward terms and was later changed several times. The original reasoning was that matching Spot’s reward list should make the Quad12 move. That reasoning was incomplete: reward names alone do not transfer behavior. Reward magnitudes, observation definitions, contact bodies, gait geometry, action scaling, actuator limits, body dimensions, and command curricula all interact.

The user also increased the planned training budget to around 6,500 iterations and asked about continuing longer. A later saved run contains a checkpoint named `model_9498.pt`. Its saved `agent.yaml` says `max_iterations: 8500`, `seed: 42`, and `num_steps_per_env: 24`. The relationship between that configuration value and the final global checkpoint number 9498 is not fully reconstructed (resume/global iteration numbering is possible). Therefore, the reliable statement is: the recorded run reached checkpoint 9498; a claim that it was exactly one uninterrupted 6,500-iteration run is not supported by the saved files.

### 5.2 Instrumented playback

The project-local playback script `scripts/rsl_rl/play.py` was instrumented to print information immediately before an environment reset, including root height, gravity projection, velocity command, measured base velocity, termination counters, strongest contact values, and recent policy actions/joint positions.

This was valuable because it separated several possible failure causes. The dog did not consistently terminate from a `base_link_contact` event. Some earlier outputs showed `non_foot_leg_contact`; other recent outputs show only `root_too_low`. In the final two runs, the dog is nearly upright according to projected gravity but is dropping quickly and terminates because root height passes the 0.12 m threshold. That is evidence of vertical support collapse, not a major roll/pitch tip-over.

The “step=0” logging issue was fixed in the project-local diagnostic output so subsequent recent traces show sequential policy steps. The policy action printed is the 12-vector from the actor; it is not a direct torque vector. The position target offset is that action multiplied by the action scale (`0.2 rad` per action unit here).

### 5.3 Training run A: long original reward configuration

Saved run:

```text
logs/rsl_rl/quad12_forward/2026-12-21_16-57-28
checkpoint: model_9498.pt
```

Saved configuration details include seed 42, `max_iterations: 8500`, 24 rollout steps per environment, 16 environments, and the original `trot_gait` weight 10.0. The original policy repeatedly collapsed after only a handful of policy steps during evaluation. TensorBoard’s final `Train/mean_episode_length` was about **4.98 policy steps**, which is approximately `4.98 * 0.02 = 0.0996 s` per episode on average. The dog therefore did not approach a 10-second episode or a walking gait.

The first reset trace showed root height falling from `0.1570 m` to about `0.1298 m` over five policy actions. Downward velocity reached about `-0.73 m/s`. One recorded reset had `non_foot_leg_contact=1` and `root_too_low=1`; others can vary. Horizontal measured speed was near zero despite commanded positive base-frame Y velocity.

### 5.4 Training run B: gait reward ablation

The first controlled reward experiment reduced `trot_gait` from 10.0 to 2.0, kept the rest of the task fixed, and used a fresh seed-42 run for 300 iterations:

```text
logs/rsl_rl/quad12_forward/2026-12-21_22-45-48_gait_w2_300
final checkpoint: model_299.pt
```

The run’s saved `env.yaml` confirms `trot_gait` weight 2.0 and `agent.yaml` confirms seed 42 and 300 iterations. RSL-RL labels the iterations starting at zero, so the final file is `model_299.pt`, not `model_300.pt`.

This did not produce walking. At the final TensorBoard sample, mean episode length was **4.88 steps** (about 0.0976 s). The playback showed root height reaching about `0.1235 m`, with a large downward velocity, and termination by `root_too_low`. The joints were being commanded away from the all-zero standing pose; the knee action components grew over the first five policy steps. This experiment demonstrated that reducing the gait reward by itself was insufficient.

### 5.5 Training run C: root-height reward

A continuous root-height tracking reward was added to provide feedback before the termination boundary. It targets the known standing root height `0.157 m`, with standard deviation `0.03 m` and weight `5.0`. The gait weight remained 2.0. A fresh seed-42 run was trained for 500 iterations:

```text
logs/rsl_rl/quad12_forward/2026-12-21_23-02-51_root_height_500
final checkpoint: model_499.pt
```

Again, iterations are indexed from zero. The final file is `model_499.pt`.

The run’s final TensorBoard values were:

- `Train/mean_episode_length = 4.84` steps, about **0.0968 s**.
- `Episode_Reward/root_height = 0.0304` (Isaac Lab logs episode sums normalized by maximum episode duration; it is not a raw instantaneous reward).
- `Episode_Reward/base_linear_velocity = 0.0167` on the same logged normalization basis.
- `Episode_Termination/root_too_low = 3.1667` in the logged termination metric. Treat that as a manager-logged aggregate, not a literal count for one episode.

Playback again terminated only on `root_too_low`. It fell from `0.1570 m` to around `0.1260 m` over five steps and had strong downward velocity. Projected gravity remained nearly vertical (`z` close to `-1`), and measured forward velocity was near zero. The latest reset trace shows all four knee actions increasing in the same direction; at step 4, knee actions are around 3.0–3.9. With action scale 0.2, this corresponds to commanded offsets around 0.60–0.78 rad relative to the zero-angle default pose.

Conclusion: adding this particular height reward and training for 500 iterations did not fix the failure. Do not describe this run as a walking policy.

### 5.6 Training run D: named `slow_command_1000`, but command range unchanged

The newest run is:

```text
logs/rsl_rl/quad12_forward/2026-12-21_23-25-53_slow_command_1000
final checkpoint: model_999.pt
seed: 42
max_iterations: 1000
```

The run name suggests the Y command was reduced, but its saved `params/env.yaml` confirms the actual command remained `lin_vel_y=(0.4, 0.6)`. The proposed config edit to `(0.15, 0.25)` was not applied before this training run. Therefore, this run must **not** be treated as a test of lower commanded speed.

Final TensorBoard values:

- `Train/mean_episode_length = 4.97` policy steps, about **0.0994 s**.
- `Train/mean_reward = 0.93097`.
- `Episode_Reward/root_height = 0.03122`.
- `Episode_Reward/base_linear_velocity = 0.01724`.
- `Episode_Reward/foot_clearance = 0.01029`.
- `Episode_Reward/trot_gait = 0.01454`.
- `Episode_Termination/root_too_low = 3.6667` in the manager-logged aggregate.

The rising mean reward did not correspond to longer episodes: average episode length stayed near five policy steps throughout training, and the root-height termination remained frequent. No successful walking has been established from this run. The exact checkpoint to play is `model_999.pt`.

## 6. Current task configuration

The active task file is:

```text
source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/quad12_rl_env_cfg.py
```

The active custom reward helper is:

```text
source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/mdp/rewards.py
```

Current important settings:

| Setting | Current value | Notes |
|---|---:|---|
| Initial root z | 0.157 m | Zero joint pose is the standing pose. |
| Position action scale | 0.2 | `default joint position + 0.2 * action`. |
| Physics dt | 0.002 s | 500 physics steps/s. |
| Decimation | 10 | 10 physics steps per policy action. |
| Policy period | 0.02 s | 50 policy actions/s. |
| Episode horizon | 10 s | 500 policy steps absent early termination. |
| Training environments | 16 | Default task setting. |
| Command base X | (0, 0) m/s | No X command. |
| Command base Y | (0.4, 0.6) m/s | Still more aggressive than intended first target of ~0.2 m/s. |
| Command yaw | (0, 0) rad/s | No turning. |
| `trot_gait` reward | 2.0 | Reduced from 10 after first run. |
| `root_height` reward | 5.0 | Target 0.157 m, std 0.03 m. |
| `foot_clearance` reward | 0.5 | Target foot height 0.06 m, std 0.04 m, only during measured swing and nontrivial command. |
| `root_too_low` termination | 0.12 m | Confirmed cause of latest resets. |
| Base/leg contact terminations | Threshold 0.0 | Contact sensor readings in recent dumps were zero for listed bodies; this does not prove all foot contacts are absent. |
| Tilt termination | 1.2 rad | Not the trigger in recent traces. |
| Actuator stiffness/damping | 25 / 1 | Provisional simulation gains, not calibrated ST3215 values. |
| Effort/velocity limits | 0.98 / 10.0 | Simulation actuator config; not yet validated against measured motor/load behavior. |

PPO config in the source currently says 6,500 maximum iterations, 24 rollout steps per environment, actor/critic hidden layers `[256,128]`, initial noise std 1.0, learning rate `1e-3`, gamma 0.99, GAE lambda 0.95, five learning epochs, and four minibatches. Recent CLI commands overrode iteration count to 300 and 500. The saved recent runs used no `clip_actions` limit (`null` in the saved YAML).

## 7. Why the “Spot reward copy” did not make this dog walk

Several reward terms have names familiar from Spot, but their meaning depends on the implementation and task context. Important discoveries from the installed Isaac Lab 2.1 source:

1. **The `0.5` velocity threshold was previously misinterpreted.** For the Spot air-time, gait, and joint-position branches inspected here, the implementation uses a condition equivalent to “command is nonzero OR body speed is above the threshold.” This task always commands nonzero +Y velocity. Therefore changing that threshold would not switch these rewards off in this task. Prior advice saying the 0.4–0.6 command straddles the threshold and causes reward branches to switch on/off was wrong.
2. **A Spot gait-timing reward is not a direct “lift a foot and move forward” objective.** It shapes timing relationships between selected feet. It does not by itself require useful horizontal displacement or safe root height.
3. **The air-time reward can provide value during contact duration as well as swing duration.** It is not equivalent to a strict swing-only foot-lift bonus.
4. **The coefficients are not portable constants.** Quad12 has different mass, dimensions, joints, limits, contact geometry, actuator assumptions, and control scaling from Spot. Reusing Spot terms without checking their contribution and behavior was an inadequate transfer strategy.
5. **Episode reward alone misled the discussion.** The policy can accrue reward in very short episodes; mean episode length and actual velocity/contact/height behavior are required to judge whether it learned locomotion.
6. **The root-height termination is not a continuous support objective.** It only ends the episode below 0.12 m. The newly added smooth root-height term did not materially extend survival in the 500-iteration run.

## 8. Mistakes and corrections made during the project

This section intentionally records errors so that the same explanations are not repeated as facts.

### 8.1 Simulator and scene setup

- The ground-plane prim was initially added under the robot’s default prim, and the user was repeatedly told to look for it at the wrong Stage location. The screenshots showed its property path and should have been used immediately to identify the parenting issue.
- Instructions to drag the ground to another parent and generic guidance about a “World” row were not sufficiently grounded in what the user’s actual Stage showed. The user eventually solved it by creating a proper world-level scene and adding the robot as a world child.
- The initial rendered simulation OOM was treated as if `--num_envs 1` should be enough. The RTX 3050 was already using memory for rendering and PhysX; headless mode was the useful workaround. Later CPU playback still rendered using GPU.

### 8.2 Task concepts and training diagnosis

- The user was at times told that the policy was merely undertrained and should receive more iterations. That was not supported once logs showed episodes ending after only about five policy steps. Increasing a training budget did not fix the actual failure mode.
- Reward changes were suggested in quick succession, including copying Spot’s rewards, without first keeping a clear controlled experiment log. This made attribution difficult and added frustration.
- There was a wrong explanation that the 0.4–0.6 m/s command range straddled a 0.5 threshold, making reward terms switch on/off. Inspection of the local implementation showed that the nonzero command already activates these branches. That earlier claim was false.
- There was too much confidence that Spot’s rewards would cause foot lift after transfer. Reward semantics, coefficients, action dimensions, dynamics, and contact naming must be checked for this robot.
- Contact and termination explanations were sometimes overconfident. Recent instrumented output shows `root_too_low=1` alone; it does not show a base/hip/thigh/knee contact termination. Contact sensor history values printed as zero should be reported as sensor values, not proof that no foot-ground contact occurred.
- Root-height and projected-gravity data show the body is nearly upright while falling vertically. Calling every failure “falling over” obscures the distinction between tip-over and loss of vertical support.
- A zero-action test was sometimes discussed as proof that the gains are correct. It only proved that the default pose remained stable in that limited test; it is not a motor calibration or locomotion validation.
- The policy action was at times discussed as if it were torque. It is a normalized policy output converted by the position action term to joint-position offsets. The target is `default + 0.2 * action` in the current configuration.

### 8.3 Commands and checkpoint handling

- The generic Isaac Lab `play.py` was recommended for this custom task. It imports `isaaclab_tasks` but not `quad12_rl.tasks`, so it failed with `Environment Template-Quad12-Rl doesn't exist`. The project-local `scripts/rsl_rl/play.py` imports and registers the custom task and is the correct entry point.
- The first playback command used the wrong script path; the checkpoint itself was not the source of that Gym registration error.
- RSL-RL checkpoint indices start at zero. A 300-iteration run ended at `model_299.pt`; a 500-iteration run ended at `model_499.pt`. Searching for `model_300.pt`/`model_500.pt` was incorrect.
- The shell variable `RUN` did not need undoing. It held the run directory; only the requested checkpoint filename was off by one.

### 8.4 Motor parameters and sim-to-real

- Statements suggesting a direct numeric conversion between ST3215 onboard PID values and Isaac Sim stiffness/damping were not justified. The firmware loops, motor torque/current mapping, internal position controller, gear ratio, control period, and Isaac Sim drive model differ. A measured system-identification procedure is needed before making a mapping.
- The current `25/1` values were carried forward as provisional effective simulation gains because the robot could stand in a simple test. They are not known to be “the ST3215 values” and should not be represented as hardware-calibrated.
- The `0.98` effort limit may deserve future verification against the actuator and robot load, but the provided rollout alone does not establish that it is the cause. The policy itself consistently commands large, same-direction knee changes while the root drops.

## 9. Research and project skills

The project-local `.agents/skills/` directory now contains eight skills:

- `isaaclab-debugging-rl-training`
- `isaaclab-training-rl-agents`
- `isaac-sim-troubleshooting`
- `isaac-sim-validator`
- `robotics-literature-researcher`
- `rl-experiment-designer`
- `quadruped-locomotion-specialist`
- `sim-to-real-specialist`

`AGENTS.md` documents when each should activate. They were intended to support a version-aware workflow: inspect the actual model/task, research before changing coefficients, run controlled experiments, debug from logs, and keep hardware transfer separate. Three focused sub-agent reviews were also requested for reward/task issues, policy/action behavior, and actuator research. The important result is not an assumed exact motor gain; the evidence did not support converting ST3215 firmware PID values directly into simulator gains.

## 10. Current state and exact unresolved problems

### Confirmed current state

- The URDF/USD and custom task load in Isaac Lab.
- The task is registered as `Template-Quad12-Rl-v0` when launched through the project-local scripts.
- Zero policy actions hold the default standing pose in the standing check.
- The latest policy does not walk. It terminates after roughly 0.1 s on average.
- Latest root height drops from `0.157 m` to about `0.126 m` in five policy actions. The latest reported reset is `root_too_low=1`, with nearly upright projected gravity and near-zero forward speed.
- The policy outputs increasing same-direction knee components rather than an obvious alternating leg sequence.
- Reducing gait weight from 10 to 2 did not fix survival. Adding the root-height term did not fix survival in 500 iterations.
- The task still commands 0.4–0.6 m/s, even though the user’s first intended target is about 0.2 m/s. This was confirmed in the saved config for the latest run; the run suffix `slow_command_1000` did not reflect a command-range change.
- No successful forward-walking checkpoint has been identified.

### Open questions that need evidence

1. Does the robot’s zero-angle standing pose and joint-axis/sign convention match the simulated articulation after conversion? It stands under zero actions, but the exact semantic direction of each positive joint command should be checked against URDF limits and motion.
2. Are all 12 actions mapped to the intended joints in the same order in the task, USD articulation, and diagnostic print? The action dimension is 12 and no confirmed ordering bug has been found, but the printed names/axes should be compared explicitly before redesigning rewards.
3. Does the `0.98` effort limit bind under the policy’s targets and actual robot mass? No torque/load evidence in the current trace answers this.
4. Are foot contact sensor channels and foot names correctly matched to all four feet? The sensor initializes, but zero strongest-contact values in a reset dump do not prove correct contact classification.
5. Is current training starting from clean weights as intended? The 300- and 500-iteration runs are fresh (no `--resume` in their commands); older long-run resume history is not fully reconstructable from chat.
6. How should command difficulty be staged? The assistant’s latest proposal is to change the Y range from `(0.4, 0.6)` to `(0.15, 0.25)` and run a fresh experiment. This change has **not** been made yet as of this document.
7. The 300- and 500-iteration runs are short diagnostics. They show the bad behavior persists at those checkpoints, not that every possible training schedule is incapable of learning. However, the older long run also failed, so simply running the same setup longer is not an evidence-based next step.

## 11. Recommended next workflow (proposal, not yet performed)

Avoid changing several rewards and motor parameters at once. First make the commanded speed match the initial goal and test whether easier commands allow the policy to keep support:

1. Change only `lin_vel_y` from `(0.4, 0.6)` to `(0.15, 0.25)` m/s. Keep `trot_gait=2.0`, the root-height reward, action scale, gains, terminations, and PPO settings unchanged.
2. Train from scratch with a recorded seed (42 for continuity) and a named run directory. Do not pass `--resume`.
3. Evaluate the final and intermediate checkpoints with the project-local play script, using CPU physics if needed for the 4 GB GPU.
4. Compare episode duration, measured base-frame +Y velocity, root height, and foot contact timing. Training reward alone is not the pass criterion.
5. If it still ends after about five policy steps, pause reward tuning and inspect joint ordering/signs, joint limits, actual targets after scale, articulation defaults, and support torques/effort limits. Do not relax the root-height termination to make a failed policy appear to survive.
6. Once it can hold height and produce a repeatable step at 0.2 m/s, raise the command range gradually toward higher speeds and only later consider turning, rough terrain, domain randomization, and sim-to-real.

The command proposed in chat for the next run is:

```bash
cd ~/new_quad_ws/quad12_rl

# First edit lin_vel_y in CommandsCfg to (0.15, 0.25).

~/IsaacLab/isaaclab.sh -p scripts/rsl_rl/train.py \
  --task Template-Quad12-Rl-v0 \
  --num_envs 16 \
  --max_iterations 1000 \
  --seed 42 \
  --run_name slow_command_1000 \
  --headless \
  --device cuda:0
```

If CUDA OOM occurs during training, stop and retry with `--device cpu`; it will take longer. Playback should use the project-local script, not Isaac Lab’s generic one:

```bash
cd ~/new_quad_ws/quad12_rl
RUN="$(ls -td logs/rsl_rl/quad12_forward/*_slow_command_1000 | head -n1)"
ls -lh "$RUN"/model_*.pt

# For 1000 iterations, the final index is normally model_999.pt.
~/IsaacLab/isaaclab.sh -p scripts/rsl_rl/play.py \
  --task Template-Quad12-Rl-v0 \
  --checkpoint "$RUN/model_999.pt" \
  --num_envs 1 \
  --device cpu
```

The `slow_command_1000` run has completed, but its saved configuration proves the command-range change was not applied. The actual lower-speed experiment is still pending. Before launching another run, edit the source and verify the saved config afterwards:

## 12. Useful files and artifacts

- [Project task configuration](source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/quad12_rl_env_cfg.py)
- [Custom reward helpers](source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/mdp/rewards.py)
- [PPO configuration](source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/agents/rsl_rl_ppo_cfg.py)
- [Project-local RSL-RL play script](scripts/rsl_rl/play.py)
- [Standing check script](scripts/standing_check.py)
- [Original long-run saved environment config](logs/rsl_rl/quad12_forward/2026-12-21_16-57-28/params/env.yaml)
- [Original long-run saved PPO config](logs/rsl_rl/quad12_forward/2026-12-21_16-57-28/params/agent.yaml)
- [Gait-weight ablation run](logs/rsl_rl/quad12_forward/2026-12-21_22-45-48_gait_w2_300)
- [Root-height reward run](logs/rsl_rl/quad12_forward/2026-12-21_23-02-51_root_height_500)
- [Robot URDF](../urdf/Quad_with_payload.urdf)
- [Converted USD used by the task](../isaac/Quad_RL_test.usd)

## 13. Current update: zero-action knee-ground contact investigation (2026-12-22)

### 13.1 Current source settings (verified in the working tree)

- Task: `Template-Quad12-Rl-v0`.
- Robot USD: `/home/nikunj/new_quad_ws/isaac/Quad_RL_test.usd`.
- Initial root position: `(0, 0, 0.157)` m; all joint defaults are currently zero in the training task.
- Position action scale: `0.05` rad per policy action unit (`use_default_offset=True`).
- PPO runner `clip_actions=1.0`; action clipping occurs before the position action scale.
- Command: base-frame Y `(0.15, 0.25)` m/s; X and yaw zero.
- `non_foot_leg_contact` checks `.*_Hip`, `.*_Thigh`, and `.*_Knee` at threshold `1.0 N`. It excludes `*_Foot`.
- Base contact threshold is 0 N; root-too-low threshold is 0.12 m; orientation limit is 1.2 rad.
- Actuator config: stiffness 25, damping 1, effort limit 2.35, velocity limit 4.7.
- No training has been run after the latest contact diagnostics. Do not assume an existing checkpoint reflects these current source settings.

### 13.2 Confirmed contact evidence

`scripts/contact_check.py` runs one visible Isaac Lab environment with zero policy actions and disables episode termination so the stance can be observed. It now creates separate per-link ContactSensors filtered to the actual ground collision prim:

```text
/World/ground/terrain/GroundPlane/CollisionPlane
```

Startup output confirmed each sensor resolves exactly one named knee/foot body and one filter slot. Crucially, after filtering to the actual ground collider, measured knee `ground` force equals its unfiltered `all` force, while foot `ground` force stays 0. This validates that the knees—not merely an unrelated object—are touching the plane. The `filter_count=1` line alone only means one filter slot exists; the nonzero filtered readings are the actual contact evidence.

At zero knee angle, the check showed approximately 5–10 N on knee links and 0 N on foot links during settling. Root height settled around 0.152 m. The contact is real, and the configured 1 N non-foot termination will correctly terminate an episode in that pose. Do not remove or relax the termination to mask this support/contact problem.

The sensor’s contact force is external collision force on that rigid body. Force transmitted internally through a fixed joint is **not** reported as contact force on the knee. If a foot body alone contacts the plane, its foot sensor sees the ground force; the knee sensor does not see the fixed-joint reaction as ground contact. A knee reading above threshold means the knee collider itself is contacting an external collider (here the ground, as the filter confirms).

### 13.3 URDF mesh transform estimate

A static calculation loaded the collision STL meshes referenced by `/home/nikunj/new_quad_ws/urdf/Quad_with_payload.urdf`, applied the URDF joint-origin transforms at zero joint angles, and placed the base at z=0.157 m. It estimated:

| Link | Lowest collision-mesh Z relative to ground |
|---|---:|
| FL_Knee | −1.35 mm |
| FR_Knee | −1.99 mm |
| BL_Knee | −1.54 mm |
| BR_Knee | −2.31 mm |
| FL_Foot | +0.94 mm |
| FR_Foot | +0.29 mm |
| BL_Foot | +0.77 mm |
| BR_Foot | −0.07 mm |

This is a raw URDF STL vertex/transform estimate, not a direct inspection of PhysX’s cooked USD collision representation. It supports the observed contact order: knee collision meshes reach the plane first, while most foot meshes are slightly clear. It does **not** prove the knee mesh is oversized or that the CAD naming/rigid-link split is wrong. The CAD engineer is being asked to verify which mesh surface is the intended ground-contacting surface and how the knee/foot link frames correspond to the real assembly.

### 13.4 Controlled +5 degree knee test

The diagnostic script gained a `--knee-angle-deg` option that changes only the initial knee targets; hips and thighs remain zero, and the policy actions remain zero. At `+5°`:

- Step 0 showed no contact, with foot link origins raised from about 3–4 mm to about 8 mm above ground.
- By step 1, base height had dropped to 0.1489 m; knee ground forces were 17–32 N, and all foot ground forces were still zero.
- By step 4, the base was at 0.1439 m, knees still carried roughly 7–9 N each, and feet remained at 0 N.

Conclusion: `+5°` is a worse support pose for this test; it lifts the feet, then the robot drops onto the knees. Do not apply +5° as the training default. The test does not yet establish which angle gives foot-only support.

### 13.5 Immediate next steps

1. Run the opposite controlled knee-angle test (`−5°`) with the existing diagnostic. This is the next single-variable pose test, not a training-config change:

   ```bash
   cd /home/nikunj/new_quad_ws/quad12_rl
   /home/nikunj/IsaacLab/isaaclab.sh -p scripts/contact_check.py \
     --device cpu --steps 5 --knee-angle-deg -5
   ```

2. Compare `ground` force per knee/foot, root height, and joint angles. A promising support pose has foot ground force carrying the robot and knee ground force below 1 N. If `−5°` still lands on knees, do not jump straight to a broad range or train; test another small negative value (for example `−2°`) separately and record it.

3. Ask the CAD engineer to verify (a) what physical part the `*_Knee.STL` and `*_Foot.STL` actually represent, (b) the intended foot contact surface, and (c) whether the URDF knee/foot link split and fixed-joint frame are placed at the correct physical boundary. Preserve the actual assembly in visuals; make collision geometry match the intended contact surface. A small foot collision pad/shape may be appropriate if that matches the hardware, but don’t add one until CAD confirms the geometry.

4. Once a stable foot-supported pose is identified, update the URDF collision/link geometry or task default as indicated by the evidence, regenerate `Quad_RL_test.usd` with the established Isaac Lab converter workflow, and rerun the zero-action filtered contact check. Keep the `non_foot_leg_contact` termination enabled.

5. Only after the foot-supported zero-action stance passes should training/playback resume. Confirm the saved run’s `env.yaml` and `agent.yaml` match current config (action scale 0.05, clip 1.0, command Y 0.15–0.25) before interpreting a run.

### 13.6 Files changed/used for this investigation

- `scripts/contact_check.py`: readable per-leg joint/body-height output, all-contact and ground-filtered forces, ground collider discovery, and `--knee-angle-deg` pose test option.
- `source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/quad12_rl_env_cfg.py`: active task/termination/action configuration; no edits were made for the knee-angle experiment.
- `source/quad12_rl/quad12_rl/tasks/manager_based/quad12_rl/agents/rsl_rl_ppo_cfg.py`: `clip_actions=1.0`.
- `../urdf/Quad_with_payload.urdf`: source collision meshes and transforms used for the static vertex estimate; no URDF edit has been made for this contact investigation.
- `../isaac/Quad_RL_test.usd`: active converted robot asset; no USD edit has been made during the latest contact investigation.

