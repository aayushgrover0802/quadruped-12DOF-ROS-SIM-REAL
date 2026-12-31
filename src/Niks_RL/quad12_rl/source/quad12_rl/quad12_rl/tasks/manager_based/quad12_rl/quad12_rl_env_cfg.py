# First manager-based RL task for the user's quadruped.
#
# The episode begins in the URDF's zero-angle standing pose. PPO receives
# body/joint state plus a small forward velocity command and learns 12
# position offsets. This task deliberately starts on a flat plane.

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

import isaaclab.envs.mdp as mdp
import isaaclab_tasks.manager_based.locomotion.velocity.mdp as velocity_mdp
import isaaclab_tasks.manager_based.locomotion.velocity.config.spot.mdp as spot_mdp
from . import mdp as quad12_mdp
import torch

def swing_foot_clearance_reward(
    env,
    command_name: str,
    asset_cfg: SceneEntityCfg,
    sensor_cfg: SceneEntityCfg,
    target_height: float,
    height_std: float,
) -> torch.Tensor:
    """Reward feet for reaching a small clearance while they are in swing.

    Feet in stance get zero clearance reward, so standing still cannot collect
    this term. The task uses a flat ground plane at world z=0.
    """
    asset = env.scene[asset_cfg.name]
    contact_sensor = env.scene.sensors[sensor_cfg.name]
    swing = contact_sensor.data.current_air_time[:, sensor_cfg.body_ids] > 0.0
    foot_z = asset.data.body_pos_w[:, asset_cfg.body_ids, 2]
    height_error = foot_z - target_height
    clearance_score = torch.exp(-torch.square(height_error / height_std))
    moving_command = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :2], dim=1) > 0.05
    return torch.sum(clearance_score * swing * moving_command.unsqueeze(1), dim=1)


QUAD12_CFG = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path="/home/nikunj/quadruped-12DOF-ROS-SIM-REAL/src/Niks_RL/isaac/Quad_RL_test_original.usd",
        activate_contact_sensors=True,
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=4,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        # Original meshes: foot pivot is 0.155 m below base_link and the knee
        # collision mesh reaches ~2 mm lower, so spawn at the measured
        # standing height to avoid initial penetration.
        pos=(0.0, 0.0, 0.157),
        joint_pos={".*": 0.0},
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.85,
    actuators={
        "legs": DCMotorCfg(
	    joint_names_expr=[".*_HipRoll", ".*_ThighP", ".*_KneeP"],
	    stiffness=25.0,
	    damping=1.0,
	    effort_limit=2.35,       # hard clip: 80% of stall = overload threshold
	    saturation_effort=2.94,  # stall torque at zero speed
	    velocity_limit=4.71,     # no-load speed, rad/s
	    armature=0.015,
	    friction=0.05,
	),
    },
)


@configclass
class Quad12RlSceneCfg(InteractiveSceneCfg):
    """Flat ground, the quadruped, and contact measurements."""

    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=1.0,
            dynamic_friction=1.0,
            restitution=0.0,
        ),
    )
    robot: ArticulationCfg = QUAD12_CFG
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/.*",
        history_length=3,
        track_air_time=True,
    )
    dome_light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.9, 0.9, 0.9), intensity=500.0),
    )


@configclass
class ActionsCfg:
    joint_pos = mdp.JointPositionActionCfg(
        asset_name="robot",
        joint_names=[".*_HipRoll", ".*_ThighP"],
        scale={".*_HipRoll": 0.05, ".*_ThighP": 0.18},
        use_default_offset=True,
    )
    knee_coupled = quad12_mdp.CoupledKneeActionCfg(
        asset_name="robot",
        thigh_joint_names=["FR_ThighP", "FL_ThighP", "BR_ThighP", "BL_ThighP"],
        knee_joint_names=["FR_KneeP", "FL_KneeP", "BR_KneeP", "BL_KneeP"],
        alpha=0.534,
        beta=0.99,
        scale=0.18,
        offset=0.0,
    )


@configclass
class CommandsCfg:
    """Start with gentle forward walking commands only."""

    base_velocity = velocity_mdp.UniformVelocityCommandCfg(
        asset_name="robot",
        resampling_time_range=(5.0, 5.0),
        rel_standing_envs=0.0,
        rel_heading_envs=0.0,
        heading_command=False,
        debug_vis=False,
        ranges=velocity_mdp.UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(0.0, 0.0),
            # Start with a modest forward command while the policy discovers
            # stepping; increase it after stable locomotion is demonstrated.
            lin_vel_y=(0.15, 0.15),  # fixed eval speed; widen only for training curricula
            ang_vel_z=(0.0, 0.0),
        ),
    )


@configclass
class ObservationsCfg:
    """Policy input: 48 values (body state, command, joints, previous action)."""

    @configclass
    class PolicyCfg(ObsGroup):
        base_lin_vel = ObsTerm(
            func=velocity_mdp.base_lin_vel,
            params={"asset_cfg": SceneEntityCfg("robot")},
            noise=Unoise(n_min=-0.1, n_max=0.1),
        )
        base_ang_vel = ObsTerm(
            func=velocity_mdp.base_ang_vel,
            params={"asset_cfg": SceneEntityCfg("robot")},
            noise=Unoise(n_min=-0.1, n_max=0.1),
        )
        projected_gravity = ObsTerm(
            func=velocity_mdp.projected_gravity,
            params={"asset_cfg": SceneEntityCfg("robot")},
            noise=Unoise(n_min=-0.05, n_max=0.05),
        )
        velocity_commands = ObsTerm(
            func=velocity_mdp.generated_commands,
            params={"command_name": "base_velocity"},
        )
        joint_pos = ObsTerm(
            func=velocity_mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot")},
            noise=Unoise(n_min=-0.02, n_max=0.02),
        )
        joint_vel = ObsTerm(
            func=velocity_mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot")},
            noise=Unoise(n_min=-0.2, n_max=0.2),
        )
        actions = ObsTerm(func=velocity_mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class RewardsCfg:
    """Spot locomotion rewards adapted to slow forward-only trot training."""

    air_time = RewTerm(
        func=spot_mdp.air_time_reward,
        weight=5.0,
        params={
            "mode_time": 0.3,
            "velocity_threshold": 0.2,
            "asset_cfg": SceneEntityCfg("robot"),
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_Knee"),
        },
    )
    base_angular_velocity = RewTerm(
        func=spot_mdp.base_angular_velocity_reward,
        weight=1.0,
        params={"std": 0.3, "asset_cfg": SceneEntityCfg("robot")},
    )
    base_linear_velocity = RewTerm(
        func=spot_mdp.base_linear_velocity_reward,
        weight=10.0,
        params={"std": 0.05, "ramp_rate": 0.5, "ramp_at_vel": 1.0, "asset_cfg": SceneEntityCfg("robot")},
    )
    root_height = RewTerm(
        func=quad12_mdp.root_height_tracking_reward,
        weight=2.0,
        params={"target_height": 0.155, "height_std": 0.015, "asset_cfg": SceneEntityCfg("robot")},
    )
    foot_clearance = RewTerm(
        func=swing_foot_clearance_reward,
        weight=0.0,
        params={
            "command_name": "base_velocity",
            "target_height": 0.06,
            "height_std": 0.04,
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_Foot"),
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_Knee"),
        },
    )
    trot_gait = RewTerm(
        func=spot_mdp.GaitReward,
        weight=2.0,
        params={
            "std": 0.1,
            "max_err": 0.2,
            "velocity_threshold": 0.2,
            "synced_feet_pair_names": (("FL_Knee", "BR_Knee"), ("FR_Knee", "BL_Knee")),
            "asset_cfg": SceneEntityCfg("robot"),
            "sensor_cfg": SceneEntityCfg("contact_forces"),
        },
    )
    action_smoothness = RewTerm(func=spot_mdp.action_smoothness_penalty, weight=-1.25)
    air_time_variance = RewTerm(
        func=spot_mdp.air_time_variance_penalty,
        weight=-1.0,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_Knee")},
    )
    base_motion = RewTerm(
        func=spot_mdp.base_motion_penalty, weight=-4.0, params={"asset_cfg": SceneEntityCfg("robot")}
    )
    base_orientation = RewTerm(
        func=spot_mdp.base_orientation_penalty, weight=-3.0, params={"asset_cfg": SceneEntityCfg("robot")}
    )
    foot_slip = RewTerm(
        func=spot_mdp.foot_slip_penalty,
        weight=-0.5,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_Foot"),
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_Knee"),
            "threshold": 0.0,
        },
    )
    joint_acceleration = RewTerm(
        func=spot_mdp.joint_acceleration_penalty,
        weight=-1.0e-4,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*")},
    )
    joint_position = RewTerm(
        func=spot_mdp.joint_position_penalty,
        weight=-0.7,
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "stand_still_scale": 5.0,
            "velocity_threshold": 0.5,
        },
    )
    joint_torques = RewTerm(
        func=spot_mdp.joint_torques_penalty,
        weight=-2.0e-3,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*")},
    )
    joint_velocity = RewTerm(
        func=spot_mdp.joint_velocity_penalty,
        weight=-1.0e-2,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*")},
    )
    joint_limits = RewTerm(
        func=quad12_mdp.joint_limit_penalty,
        weight=-2.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*")},
    )
    knee_contact = RewTerm(
        func=quad12_mdp.contact_force_penalty,
        weight=-0.02,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_Knee"),
            # ~7.8 N/knee is normal standing load (3.19 kg / 4 legs);
            # penalise only force above that, i.e. dragging/slamming knees.
            "threshold": 12.0,
        },
    )


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    base_link_contact = DoneTerm(
        func=velocity_mdp.illegal_contact,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="base_link"),
            "threshold": 0.0,
        },
    )
    non_foot_leg_contact = DoneTerm(
        func=velocity_mdp.illegal_contact,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=[".*_Hip", ".*_Thigh"]  # knee excluded: its mesh covers the foot
            ),
            "threshold": 1.0,
        },
    )
    fallen_over = DoneTerm(
        func=mdp.bad_orientation,
        params={"asset_cfg": SceneEntityCfg("robot"), "limit_angle": 1.2},
    )
    root_too_low = DoneTerm(
        func=mdp.root_height_below_minimum,
        params={"asset_cfg": SceneEntityCfg("robot"), "minimum_height": 0.12},
    )


@configclass
class Quad12RlEnvCfg(ManagerBasedRLEnvCfg):
    """Train a quadruped to track a low forward walking speed."""

    scene: Quad12RlSceneCfg = Quad12RlSceneCfg(num_envs=16, env_spacing=2.0)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self):
        self.decimation = 10
        self.episode_length_s = 15.0
        self.sim.dt = 0.002
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.scene.contact_forces.update_period = self.sim.dt
        self.viewer.eye = (1.5, -1.5, 1.0)
        self.viewer.origin_type = "world"
        self.viewer.asset_name = "robot"
