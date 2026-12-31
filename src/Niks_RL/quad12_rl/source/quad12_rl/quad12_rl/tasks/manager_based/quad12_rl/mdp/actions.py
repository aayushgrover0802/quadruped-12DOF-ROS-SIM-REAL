# mdp/actions.py (new file, or alongside existing custom terms)
import torch
from isaaclab.managers import ActionTerm, ActionTermCfg
from isaaclab.assets import Articulation
from isaaclab.utils import configclass
from dataclasses import MISSING

class CoupledKneeAction(ActionTerm):
    cfg: "CoupledKneeActionCfg"

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._asset: Articulation = env.scene[cfg.asset_name]
        # explicit, leg-matched ordering -- do NOT rely on regex order
        self.thigh_ids, _ = self._asset.find_joints(cfg.thigh_joint_names, preserve_order=True)
        self.knee_ids, _ = self._asset.find_joints(cfg.knee_joint_names, preserve_order=True)
        self.alpha = cfg.alpha
        self.beta = cfg.beta
        self.scale = cfg.scale
        self.offset = cfg.offset
        self._raw_actions = torch.zeros(env.num_envs, len(self.knee_ids), device=env.device)
        self._theta_srv = torch.zeros_like(self._raw_actions)

    @property
    def action_dim(self) -> int:
        return len(self.knee_ids)

    @property
    def raw_actions(self):
        return self._raw_actions

    @property
    def processed_actions(self):
        return self._theta_srv

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        self._theta_srv = self._raw_actions * self.scale + self.offset

    def apply_actions(self):
        q_thigh = self._asset.data.joint_pos[:, self.thigh_ids]
        q_knee_target = self.alpha * self._theta_srv - self.beta * q_thigh
        self._asset.set_joint_position_target(q_knee_target, joint_ids=self.knee_ids)


@configclass
class CoupledKneeActionCfg(ActionTermCfg):
    class_type: type = CoupledKneeAction
    thigh_joint_names: list = MISSING
    knee_joint_names: list = MISSING
    alpha: float = 0.534
    beta: float = 0.99
    scale: float = 0.18
    offset: float = 0.0
