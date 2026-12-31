# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

"""Hold the robot's configured default joint pose and report tracking error."""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--task", default="Template-Quad12-Rl-v0")
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--report_every", type=int, default=50, help="Report every N policy steps (50 = 1 sim second).")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import gymnasium as gym
import torch
import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg
import quad12_rl.tasks  # noqa: F401


def main():
    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
    env = gym.make(args.task, cfg=env_cfg)
    env.reset()

    raw_env = env.unwrapped
    robot = raw_env.scene["robot"]
    names = robot.joint_names
    print("[CHECK] Zero actions hold the task's default joint pose.")
    print("[CHECK] Angles are radians; error = target - measured position.")
    print("[CHECK] This task uses an implicit actuator; applied_torque is not a reliable readout of its internal PhysX drive torque.")

    actions = torch.zeros(env.action_space.shape, device=raw_env.device)
    step = 0
    with torch.inference_mode():
        while simulation_app.is_running():
            env.step(actions)
            step += 1
            if step % args.report_every == 0:
                data = robot.data
                target = data.joint_pos_target[0].detach().cpu()
                measured = data.joint_pos[0].detach().cpu()
                error = target - measured
                velocity = data.joint_vel[0].detach().cpu()
                print(f"\n[CHECK] t={step * raw_env.step_dt:.2f}s root_z={data.root_pos_w[0, 2].item():.4f} m")
                print("joint                         target(rad)  actual(rad)  error(rad)  velocity(rad/s)")
                for name, tgt, pos, err, vel in zip(names, target, measured, error, velocity):
                    print(f"{name:28s} {tgt.item():11.4f} {pos.item():12.4f} {err.item():11.4f} {vel.item():15.4f}")
                print(f"max_abs_error={error.abs().max().item():.4f} rad")

    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
