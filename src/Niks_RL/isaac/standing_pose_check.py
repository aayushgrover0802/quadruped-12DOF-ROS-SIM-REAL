"""Run in Isaac Sim's Script Editor on a paused stage.

Reports the whole-robot COM and checks whether its ground projection is inside
the rectangle formed by the four feet. It does not solve IK; it validates the
joint pose currently visible in the stage.
"""

import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics


ROBOT_ROOT = "/World/QuadURDFcad4_0"
BASE_LINK = "base_link"
FOOTS = ("FL_Foot", "FR_Foot", "BL_Foot", "BR_Foot")
COM_MARKER = "/World/StandingPose_COM"

stage = omni.usd.get_context().get_stage()
meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage) or 1.0


def find_link(name):
    under_root = [
        prim for prim in stage.Traverse()
        if prim.IsValid()
        and prim.GetName() == name
        and str(prim.GetPath()).startswith(ROBOT_ROOT + "/")
    ]
    if not under_root:
        raise RuntimeError("Missing %s under %s" % (name, ROBOT_ROOT))
    return under_root[0]


base = find_link(BASE_LINK)
cache = UsdGeom.XformCache(Usd.TimeCode.Default())
world_from_base = cache.GetLocalToWorldTransform(base)
base_from_world = world_from_base.GetInverse()

total_mass = 0.0
weighted = Gf.Vec3d(0.0, 0.0, 0.0)

for prim in stage.Traverse():
    if not str(prim.GetPath()).startswith(ROBOT_ROOT + "/"):
        continue
    if not prim.HasAPI(UsdPhysics.MassAPI):
        continue

    mass_api = UsdPhysics.MassAPI(prim)
    mass = mass_api.GetMassAttr().Get()
    if mass is None or mass <= 0.0:
        continue

    local_com = mass_api.GetCenterOfMassAttr().Get() or Gf.Vec3f(0, 0, 0)
    world_com = cache.GetLocalToWorldTransform(prim).Transform(
        Gf.Vec3d(local_com[0], local_com[1], local_com[2])
    )
    base_com = base_from_world.Transform(world_com)

    total_mass += float(mass)
    weighted += float(mass) * base_com

if total_mass <= 0.0:
    raise RuntimeError("No positive MassAPI entries found")

com = weighted / total_mass
com_m = [float(v) * meters_per_unit for v in com]

print("\n========== STANDING POSE CHECK ==========")
print("Robot:", ROBOT_ROOT)
print("Total mass: %.4f kg" % total_mass)
print("COM in base_link: x=%+.1f mm, y=%+.1f mm, z=%+.1f mm" % tuple(v * 1000 for v in com_m))

feet = {}
for name in FOOTS:
    prim = find_link(name)
    world_p = cache.GetLocalToWorldTransform(prim).Transform(Gf.Vec3d(0, 0, 0))
    base_p = base_from_world.Transform(world_p)
    p = [float(v) * meters_per_unit for v in base_p]
    feet[name] = p
    print("%-8s base=(%+.1f, %+.1f, %+.1f) mm; world_z=%+.1f mm" % (
        name, p[0] * 1000, p[1] * 1000, p[2] * 1000,
        float(world_p[2]) * meters_per_unit * 1000))

xs = [p[0] for p in feet.values()]
ys = [p[1] for p in feet.values()]
support_center_x = (min(xs) + max(xs)) / 2.0
support_center_y = (min(ys) + max(ys)) / 2.0
x_margin = min(com_m[0] - min(xs), max(xs) - com_m[0])
y_margin = min(com_m[1] - min(ys), max(ys) - com_m[1])

print("Support rectangle: %.1f mm wide x %.1f mm long" % (
    (max(xs) - min(xs)) * 1000, (max(ys) - min(ys)) * 1000))
print("Support center in base_link: x=%+.3f mm, y=%+.3f mm" % (
    support_center_x * 1000, support_center_y * 1000))
print("COM offset from support center: x=%+.3f mm, y=%+.3f mm" % (
    (com_m[0] - support_center_x) * 1000,
    (com_m[1] - support_center_y) * 1000))
print("COM margin: X=%+.1f mm, Y=%+.1f mm" % (x_margin * 1000, y_margin * 1000))
if x_margin > 0 and y_margin > 0:
    print("RESULT: COM projection is INSIDE the support rectangle")
else:
    print("RESULT: COM projection is OUTSIDE the support rectangle")

marker = UsdGeom.Sphere.Define(stage, COM_MARKER)
marker.CreateRadiusAttr(0.012 / meters_per_unit)
marker_xform = UsdGeom.Xformable(marker.GetPrim())
marker_translate = None
for op in marker_xform.GetOrderedXformOps():
    if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
        marker_translate = op
        break
if marker_translate is None:
    marker_translate = marker_xform.AddTranslateOp()
marker_translate.Set(world_from_base.Transform(Gf.Vec3d(*com)))
marker.CreateDisplayColorAttr().Set([Gf.Vec3f(1.0, 0.0, 0.0)])
print("Red COM marker: %s" % COM_MARKER)
print("=========================================\n")
