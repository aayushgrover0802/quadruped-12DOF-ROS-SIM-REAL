import argparse
from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--steps", type=int, default=30)
parser.add_argument(
    "--knee-angle-deg",
    type=float,
    default=0.0,
    help="Initial knee angle for the zero-action pose test (positive angles per the measured joint direction).",
)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
simulation_app = AppLauncher(args).app

import gymnasium as gym
import torch
import quad12_rl.tasks  # registers the task
import omni.usd
from pxr import UsdPhysics
from isaaclab.sensors import ContactSensorCfg
from isaaclab_tasks.utils import parse_env_cfg

TASK = "Template-Quad12-Rl-v0"
LEGS = ("FL", "FR", "BL", "BR")
cfg = parse_env_cfg(TASK, device=args.device, num_envs=1)
# Keep hip and thigh at zero; vary only the knee default to test whether flexing
# the knee lifts its collision mesh clear of the ground.
knee_angle_rad = args.knee_angle_deg * torch.pi / 180.0
cfg.scene.robot.init_state.joint_pos = {
    **{f"{leg}_HipRoll": 0.0 for leg in LEGS},
    **{f"{leg}_ThighP": 0.0 for leg in LEGS},
    **{f"{leg}_KneeP": knee_angle_rad for leg in LEGS},
}
# A filtered ContactSensor must target one rigid body. Create one per knee/foot
# so the force matrix isolates contacts against the ground from other contacts.
contact_sensor_names = {}
for leg in LEGS:
    for part in ("Knee", "Foot"):
        body_name = f"{leg}_{part}"
        sensor_name = f"{body_name.lower()}_ground_contact"
        contact_sensor_names[body_name] = sensor_name
        setattr(
            cfg.scene,
            sensor_name,
            ContactSensorCfg(
                prim_path=f"{{ENV_REGEX_NS}}/Robot/{body_name}",
                # The actual collision shape is nested under the imported plane.
                filter_prim_paths_expr=["/World/ground/terrain/GroundPlane/CollisionPlane"],
                history_length=0,
            ),
        )
cfg.terminations.base_link_contact = None      # switch these off so nothing resets
cfg.terminations.non_foot_leg_contact = None
cfg.terminations.root_too_low = None
cfg.terminations.fallen_over = None

env = gym.make(TASK, cfg=cfg)
env.reset()
u = env.unwrapped
robot, sensor = u.scene["robot"], u.scene["contact_forces"]
zeros = torch.zeros(1, u.action_manager.total_action_dim, device=u.device)
# Hold the requested knee angle: q_knee = 0.534*theta_srv - 0.99*q_thigh, q_thigh=0,
# theta_srv = action*0.18  ->  action = q_knee / 0.534 / 0.18 (knee-servo indices 8-11)
zeros[0, 8:12] = knee_angle_rad / 0.534 / 0.18
sensor_body_ids = {name: i for i, name in enumerate(sensor.body_names)}
robot_body_ids = {name: i for i, name in enumerate(robot.body_names)}
joint_ids = {name: i for i, name in enumerate(robot.joint_names)}
stage = omni.usd.get_context().get_stage()
ground_colliders = [
    prim.GetPath().pathString
    for prim in stage.Traverse()
    if prim.GetPath().pathString.startswith("/World/ground") and prim.HasAPI(UsdPhysics.CollisionAPI)
]

print("\nZero-action stance check")
print(f"Initial knee target: {args.knee_angle_deg:+.1f} deg (all hips and thighs at 0 deg)")
print("Knee/foot height is the rigid-body origin height; force is the sensor's net contact-force magnitude.")
print(
    "Ground force is filtered against /World/ground/terrain/GroundPlane/CollisionPlane; "
    "joint angles are in degrees.\n"
)
print("Ground collider prims:", ground_colliders or "NONE FOUND")
for body_name, sensor_name in contact_sensor_names.items():
    ground_sensor = u.scene[sensor_name]
    print(
        f"  {body_name}: sensor bodies={ground_sensor.body_names}, "
        f"filter_count={ground_sensor.contact_physx_view.filter_count}, "
        f"force_matrix_shape={tuple(ground_sensor.data.force_matrix_w.shape)}"
    )
if not ground_colliders:
    raise RuntimeError("No collision prim found below /World/ground; ground-filtered results cannot be trusted.")

for t in range(args.steps):
    env.step(zeros)
    force = sensor.data.net_forces_w[0].norm(dim=-1)
    root_z = robot.data.root_pos_w[0, 2].item()
    print(f"Step {t:02d} | base height {root_z:.4f} m")
    for leg in LEGS:
        knee, foot = f"{leg}_Knee", f"{leg}_Foot"
        knee_f = force[sensor_body_ids[knee]].item()
        foot_f = force[sensor_body_ids[foot]].item()
        knee_ground_sensor = u.scene[contact_sensor_names[knee]]
        foot_ground_sensor = u.scene[contact_sensor_names[foot]]
        knee_ground_data = knee_ground_sensor.data.force_matrix_w
        foot_ground_data = foot_ground_sensor.data.force_matrix_w
        if knee_ground_data is None or foot_ground_data is None:
            raise RuntimeError("Ground-filtered contact force matrix was not initialized.")
        knee_ground_f = knee_ground_data[0, 0].norm(dim=-1).sum().item()
        foot_ground_f = foot_ground_data[0, 0].norm(dim=-1).sum().item()
        knee_z = robot.data.body_pos_w[0, robot_body_ids[knee], 2].item()
        foot_z = robot.data.body_pos_w[0, robot_body_ids[foot], 2].item()
        print(
            f"  {leg}: knee z={knee_z:.4f} m, all={knee_f:6.2f} N, ground={knee_ground_f:6.2f} N | "
            f"foot z={foot_z:.4f} m, all={foot_f:6.2f} N, ground={foot_ground_f:6.2f} N"
        )

    q = robot.data.joint_pos[0]
    angle_groups = []
    for leg in LEGS:
        values = []
        for suffix in ("HipRoll", "ThighP", "KneeP"):
            name = f"{leg}_{suffix}"
            values.append(f"{suffix.removesuffix('P').replace('HipRoll', 'Hip')}={torch.rad2deg(q[joint_ids[name]]).item():+.1f}°")
        angle_groups.append(f"{leg} [{', '.join(values)}]")
    print("  joints: " + " | ".join(angle_groups))
env.close(); simulation_app.close()
