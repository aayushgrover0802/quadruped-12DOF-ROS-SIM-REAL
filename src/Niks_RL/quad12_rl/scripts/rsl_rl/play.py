# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to play a checkpoint if an RL agent from RSL-RL."""

"""Launch Isaac Sim Simulator first."""

import argparse
from collections import deque

from isaaclab.app import AppLauncher

# local imports
import cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument("--video_length", type=int, default=200, help="Length of the recorded video (in steps).")
parser.add_argument(
    "--disable_fabric", action="store_true", default=False, help="Disable fabric and use USD I/O operations."
)
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument(
    "--use_pretrained_checkpoint",
    action="store_true",
    help="Use the pre-trained checkpoint from Nucleus.",
)
parser.add_argument("--real-time", action="store_true", default=False, help="Run in real-time, if possible.")
# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
# always enable cameras to record video
if args_cli.video:
    args_cli.enable_cameras = True

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import gymnasium as gym
import os
import time
import torch

from rsl_rl.runners import OnPolicyRunner

from isaaclab.envs import DirectMARLEnv, multi_agent_to_single_agent
from isaaclab.utils.assets import retrieve_file_path
from isaaclab.utils.dict import print_dict
from isaaclab.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlVecEnvWrapper, export_policy_as_jit, export_policy_as_onnx

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import get_checkpoint_path, parse_env_cfg

import quad12_rl.tasks  # noqa: F401


def main():
    """Play with RSL-RL agent."""
    # parse configuration
    env_cfg = parse_env_cfg(
        args_cli.task, device=args_cli.device, num_envs=args_cli.num_envs, use_fabric=not args_cli.disable_fabric
    )
    agent_cfg: RslRlOnPolicyRunnerCfg = cli_args.parse_rsl_rl_cfg(args_cli.task, args_cli)

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    if args_cli.use_pretrained_checkpoint:
        resume_path = get_published_pretrained_checkpoint("rsl_rl", args_cli.task)
        if not resume_path:
            print("[INFO] Unfortunately a pre-trained checkpoint is currently unavailable for this task.")
            return
    elif args_cli.checkpoint:
        resume_path = retrieve_file_path(args_cli.checkpoint)
    else:
        resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)

    log_dir = os.path.dirname(resume_path)

    # create isaac environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)

    # convert to single-agent instance if required by the RL algorithm
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    # wrap for video recording
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "play"),
            "step_trigger": lambda step: step == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] Recording videos during training.")
        print_dict(video_kwargs, nesting=4)
        env = gym.wrappers.RecordVideo(env, **video_kwargs)

    # wrap around environment for rsl-rl
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

    # Show the resolved policy action order explicitly. The configured regex
    # selects joints in the articulation's resolved order, which is easy to
    # confuse with the simulator's joint tensor order.
    action_term = env.unwrapped.action_manager.get_term("joint_pos")
    action_joint_names = action_term._joint_names
    action_joint_ids = action_term._joint_ids
    if isinstance(action_joint_ids, slice):
        action_joint_ids = list(range(env.unwrapped.scene["robot"].num_joints))[action_joint_ids]
    print("[INFO] Policy action mapping (index -> joint name [articulation id]):")
    for action_index, (joint_name, joint_id) in enumerate(zip(action_joint_names, action_joint_ids)):
        print(f"  {action_index:02d} -> {joint_name} [{joint_id}]")

    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    # load previously trained model
    ppo_runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    ppo_runner.load(resume_path)

    # obtain the trained policy for inference
    policy = ppo_runner.get_inference_policy(device=env.unwrapped.device)

    # extract the neural network module
    # we do this in a try-except to maintain backwards compatibility.
    try:
        # version 2.3 onwards
        policy_nn = ppo_runner.alg.policy
    except AttributeError:
        # version 2.2 and below
        policy_nn = ppo_runner.alg.actor_critic

    # export policy to onnx/jit
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(policy_nn, ppo_runner.obs_normalizer, path=export_model_dir, filename="policy.pt")
    export_policy_as_onnx(
        policy_nn, normalizer=ppo_runner.obs_normalizer, path=export_model_dir, filename="policy.onnx"
    )

    dt = env.unwrapped.step_dt

    # reset environment
    obs, _ = env.get_observations()
    timestep = 0
    # Keep a short pre-reset trace so a reset does not erase the fall sequence.
    recent_states = deque(maxlen=8)
    # simulate environment
    while simulation_app.is_running():
        start_time = time.time()
        # run everything in inference mode
        with torch.inference_mode():
            # agent stepping
            actions = policy(obs)
            # Keep the last pre-step state because ManagerBasedRLEnv resets
            # done environments inside env.step() before returning to this loop.
            raw_env = env.unwrapped
            robot = raw_env.scene["robot"]
            pre_step_state = {
                "root_height": robot.data.root_pos_w[0, 2].item(),
                "projected_gravity": robot.data.projected_gravity_b[0].cpu().tolist(),
                "command": raw_env.command_manager.get_command("base_velocity")[0].cpu().tolist(),
                "base_velocity": robot.data.root_lin_vel_b[0].cpu().tolist(),
                "base_angular_velocity": robot.data.root_ang_vel_b[0].cpu().tolist(),
            }
            if timestep % 25 == 0:
                bv = pre_step_state["base_velocity"]
                cmd = pre_step_state["command"]
                print(f"step={timestep} vx={bv[0]:+.4f} vy={bv[1]:+.4f} vz={bv[2]:+.4f} "
                      f"wz={pre_step_state['base_angular_velocity'][2]:+.4f} "
                      f"cmd_vx={cmd[0]:+.3f} cmd_vy={cmd[1]:+.3f} cmd_wz={cmd[2]:+.3f} "
                      f"z={pre_step_state['root_height']:.4f} "
              	      f"joint_pos={[round(j,3) for j in robot.data.joint_pos[0].cpu().tolist()]}")
            sensor = raw_env.scene.sensors["contact_forces"]
            contact_history = sensor.data.net_forces_w_history[0]
            pre_step_contact_norms = contact_history.norm(dim=-1).amax(dim=0).cpu()
            contact_body_names = sensor.body_names
            state_record = {
                "step": timestep,
                "action": actions[0].detach().cpu().tolist(),
                "joint_pos": robot.data.joint_pos[0].detach().cpu().tolist(),
                "root_height": robot.data.root_pos_w[0, 2].item(),
                "vertical_velocity": robot.data.root_lin_vel_w[0, 2].item(),
            }
            # env stepping
            obs, _, dones, extras = env.step(actions)
            # These are Isaac Lab estimates for implicit drives, read immediately
            # after this action has been sent to PhysX. They are not solver telemetry.
            state_record["computed_torque"] = robot.data.computed_torque[0].detach().cpu().tolist()
            state_record["applied_torque"] = robot.data.applied_torque[0].detach().cpu().tolist()
            state_record["effort_limit"] = robot.data.joint_effort_limits[0].detach().cpu().tolist()
            recent_states.append(state_record)

        timestep += 1
        if bool(dones[0].item()):
            print("\n[RESET] environment 0 ended; state immediately before final step:")
            print(f"  root height: {pre_step_state['root_height']:.4f} m")
            print(f"  projected gravity (body): {pre_step_state['projected_gravity']}")
            print(f"  command (base frame): {pre_step_state['command']} m/s, rad/s")
            print(f"  measured base velocity: {pre_step_state['base_velocity']} m/s")
            print(f"  measured base angular velocity: {pre_step_state['base_angular_velocity']} rad/s")
            print("  termination counters for the episode:")
            log = extras.get("log", {})
            for name in raw_env.termination_manager.active_terms:
                key = f"Episode_Termination/{name}"
                print(f"    {name}: {log.get(key, 'not returned')}")

            print("  strongest body contact in sensor history before final step (N):")
            for body_id in pre_step_contact_norms.argsort(descending=True)[:8].tolist():
                print(f"    {contact_body_names[body_id]}: {pre_step_contact_norms[body_id].item():.4f}")
            print("  last policy steps before reset (torque values are Isaac Lab estimates for implicit drives):")
            for state in recent_states:
                saturation = [
                    abs(applied) >= limit * 0.99
                    for applied, limit in zip(state["applied_torque"], state["effort_limit"])
                    if limit > 0.0
                ]
                saturated_count = sum(saturation)
                print(
                    f"    step={state['step']} z={state['root_height']:.4f} "
                    f"vz={state['vertical_velocity']:.4f} "
                    f"sat_est={saturated_count}/{len(saturation)} "
                    f"action={state['action']} joint_pos={state['joint_pos']} "
                    f"computed_effort={state['computed_torque']} "
                    f"applied_effort_est={state['applied_torque']} "
                    f"effort_limit={state['effort_limit']}"
                )
            recent_states.clear()
        if args_cli.video:
            # Exit the play loop after recording one video
            if timestep == args_cli.video_length:
                break

        # time delay for real-time evaluation
        sleep_time = dt - (time.time() - start_time)
        if args_cli.real_time and sleep_time > 0:
            time.sleep(sleep_time)

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
