# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

import torch
from typing import TYPE_CHECKING

from isaaclab.assets import Articulation
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import wrap_to_pi

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def joint_pos_target_l2(env: ManagerBasedRLEnv, target: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize joint position deviation from a target value."""
    # extract the used quantities (to enable type-hinting)
    asset: Articulation = env.scene[asset_cfg.name]
    # wrap the joint positions to (-pi, pi)
    joint_pos = wrap_to_pi(asset.data.joint_pos[:, asset_cfg.joint_ids])
    # compute the reward
    return torch.sum(torch.square(joint_pos - target), dim=1)


def root_height_tracking_reward(
    env: ManagerBasedRLEnv, target_height: float, height_std: float, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Reward maintaining the measured standing root height over flat ground."""
    asset: Articulation = env.scene[asset_cfg.name]
    root_height = asset.data.root_pos_w[:, 2]
    return torch.exp(-torch.square((root_height - target_height) / height_std))
def joint_limit_penalty(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize joint positions that fall outside the soft (safety-margin) limits."""
    asset: Articulation = env.scene[asset_cfg.name]
    joint_pos = asset.data.joint_pos[:, asset_cfg.joint_ids]
    soft_limits = asset.data.soft_joint_pos_limits[:, asset_cfg.joint_ids, :]
    lower, upper = soft_limits[..., 0], soft_limits[..., 1]
    
    below = torch.clamp(lower - joint_pos, min=0.0)
    above = torch.clamp(joint_pos - upper, min=0.0)
    return torch.sum(below + above, dim=1)


def contact_force_penalty(env: ManagerBasedRLEnv, sensor_cfg: SceneEntityCfg, threshold: float) -> torch.Tensor:
    """Penalise contact force above a threshold on the selected bodies.

    Used for the knees: with the original collision meshes the knee mesh
    extends to the foot, so normal foot contact registers on the knee body
    and must not terminate the episode. Standing load is ~7.8 N per knee;
    only excess force (dragging, slamming, falling onto knees) is penalised.
    """
    sensor = env.scene.sensors[sensor_cfg.name]
    forces = torch.linalg.norm(sensor.data.net_forces_w[:, sensor_cfg.body_ids], dim=-1)
    return torch.sum(torch.clamp(forces - threshold, min=0.0), dim=1)
