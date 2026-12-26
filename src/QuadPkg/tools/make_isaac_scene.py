#!/usr/bin/env python3
"""
Run with Isaac Sim's Python:
    ~/isaacsim/python.sh src/QuadPkg/tools/make_isaac_scene.py \
        --urdf /abs/path/to/go2_rezero.urdf \
        --spawn-z 0.30

Automatically saves to: src/QuadPkg/isaac/scenes/<urdf_stem>_scene.usd
(unless you explicitly pass --out to override it).
"""
import argparse
import os

from isaacsim import SimulationApp

PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DEFAULT_SCENES_DIR = os.path.join(PKG_DIR, "isaac", "scenes")

ap = argparse.ArgumentParser()
ap.add_argument("--urdf", required=True, help="Path to *_rezero.urdf")
ap.add_argument("--out", default=None, help="Optional custom output .usd path")
ap.add_argument("--spawn-z", type=float, default=0.30, help="Root spawn height in meters")
ap.add_argument("--stiffness", type=float, default=400.0)
ap.add_argument("--damping", type=float, default=20.0)
ap.add_argument("--max-force", type=float, default=100.0)
args, _ = ap.parse_known_args()

robot_name = os.path.splitext(os.path.basename(args.urdf))[0]
out_path = os.path.abspath(args.out) if args.out else os.path.join(DEFAULT_SCENES_DIR, f"{robot_name}_scene.usd")

# Launch headless Isaac Sim
simulation_app = SimulationApp({"headless": True})

import omni.graph.core as og
import omni.kit.commands
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()
from pxr import Gf, UsdGeom, UsdPhysics
from isaacsim.asset.importer.urdf import _urdf

# 1. Fresh stage + Ground Plane + Lighting
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
stage = omni.usd.get_context().get_stage()

# 2. Import URDF
status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
import_config.merge_fixed_joints = False
import_config.fix_base = False
import_config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
import_config.default_drive_strength = args.stiffness
import_config.default_position_drive_damping = args.damping

result, prim_path = omni.kit.commands.execute(
    "URDFParseAndImportFile",
    urdf_path=os.path.abspath(args.urdf),
    import_config=import_config,
)
if not result:
    raise RuntimeError(f"Failed to import URDF: {args.urdf}")

# Set spawn height Z so feet clear the ground plane
xform = UsdGeom.Xformable(stage.GetPrimAtPath(prim_path))
translate_op = next(
    (op for op in xform.GetOrderedXformOps() if op.GetOpName() == "xformOp:translate"),
    None,
)
if translate_op is None:
    translate_op = xform.AddTranslateOp()
translate_op.Set(Gf.Vec3d(0.0, 0.0, args.spawn_z))

# Apply max force to all revolute drives
for prim in stage.Traverse():
    if prim.HasAPI(UsdPhysics.DriveAPI):
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if drive:
            drive.CreateMaxForceAttr(args.max_force)

# 3. Build ROS 2 Action Graph (/clock, /joint_states pub, /joint_command sub)
graph_path = "/ActionGraph"
keys = og.Controller.Keys
og.Controller.edit(
    {"graph_path": graph_path, "evaluator_name": "execution"},
    {
        keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
            ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
        ],
        keys.CONNECT: [
            ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
            ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
            ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
            ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
            ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
        ],
        keys.SET_VALUES: [
            ("PublishJointState.inputs:topicName", "/joint_states"),
            ("SubscribeJointState.inputs:topicName", "/joint_command"),
            ("PublishJointState.inputs:targetPrim", prim_path),
            ("ArticulationController.inputs:targetPrim", prim_path),
        ],
    },
)

# 4. Save USD stage to src/QuadPkg/isaac/scenes/
os.makedirs(os.path.dirname(out_path), exist_ok=True)
stage.Export(out_path)
print(f"Saved Isaac Sim scene to {out_path}")

simulation_app.close()