"""Snap the imported quadruped so the average foot height equals GROUND_Z.

Run in Isaac Sim's Script Editor while the timeline is paused.
This changes only the top-level robot placement in the world; it does not
change joints, link geometry, masses, or the URDF.
"""

import omni.usd
from pxr import Gf, Usd, UsdGeom


ROBOT_ROOT = "/World/QuadURDFcad4_0"
FOOTS = ("FL_Foot", "FR_Foot", "BL_Foot", "BR_Foot")
GROUND_Z = 0.0

stage = omni.usd.get_context().get_stage()
root = stage.GetPrimAtPath(ROBOT_ROOT)

if not root.IsValid():
    raise RuntimeError("Robot root not found: " + ROBOT_ROOT)

cache = UsdGeom.XformCache(Usd.TimeCode.Default())
foot_positions = []

for foot_name in FOOTS:
    matches = [
        prim for prim in stage.Traverse()
        if prim.IsValid()
        and prim.GetName() == foot_name
        and str(prim.GetPath()).startswith(ROBOT_ROOT + "/")
    ]

    if not matches:
        candidates = [
            str(prim.GetPath()) for prim in stage.Traverse()
            if prim.IsValid() and "Foot" in prim.GetName()
        ]
        raise RuntimeError(
            "Foot %s not found under %s. Foot-like prims in the stage: %s"
            % (foot_name, ROBOT_ROOT, ", ".join(candidates) or "(none)")
        )

    foot = matches[0]
    world_position = cache.GetLocalToWorldTransform(foot).Transform(
        Gf.Vec3d(0.0, 0.0, 0.0)
    )
    foot_positions.append(world_position)
    print("%s world Z before: %.6f m" % (foot_name, world_position[2]))

average_foot_z = sum(p[2] for p in foot_positions) / len(foot_positions)
delta_z = GROUND_Z - average_foot_z

root_xform = UsdGeom.Xformable(root)
translate_op = None

for op in root_xform.GetOrderedXformOps():
    if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
        translate_op = op
        break

if translate_op is None:
    translate_op = root_xform.AddTranslateOp()
    old_translation = Gf.Vec3d(0.0, 0.0, 0.0)
else:
    old_translation = translate_op.Get() or Gf.Vec3d(0.0, 0.0, 0.0)

new_translation = Gf.Vec3d(
    old_translation[0],
    old_translation[1],
    old_translation[2] + delta_z,
)
translate_op.Set(new_translation)

print("Average foot Z before: %.9f m" % average_foot_z)
print("Moved robot by Z: %.9f m" % delta_z)
print("New root translation: %s" % new_translation)
print("Run standing_pose_check.py to verify all four feet and the COM.")
