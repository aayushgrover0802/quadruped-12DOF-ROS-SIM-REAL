"""Measure each foot's motion relative to base_link and world while Isaac is playing.

Run this in Isaac Sim's Script Editor after pressing Play and starting the gait.
It samples five seconds of simulation time. Equal foot ranges relative to base_link
do not mean equal clearance over the ground when the body is tilted.
"""
import math

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom


ROBOT_ROOT_HINT = "/World/QuadURDFcad4_0"
LEGS = ("FL", "FR", "BL", "BR")
RECORD_SECONDS = 5.0


class FootHeightRecorder:
    def __init__(self):
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.up_axis = str(UsdGeom.GetStageUpAxis(self.stage))
        self.world_up = Gf.Vec3d(0, 1, 0) if self.up_axis == "Y" else Gf.Vec3d(0, 0, 1)
        self.world_height_axis = 1 if self.up_axis == "Y" else 2
        self.base = self._find_link("base_link")
        self.feet = {leg: self._find_link(f"{leg}_Foot") for leg in LEGS}
        missing = [name for name, prim in
                   [("base_link", self.base), *self.feet.items()]
                   if prim is None]
        if missing:
            candidates = [
                str(prim.GetPath()) for prim in self.stage.Traverse()
                if any(token in prim.GetName().lower()
                       for token in ("quad", "base_link", "foot"))
            ]
            raise RuntimeError(
                "Could not find robot link prim(s): " + ", ".join(missing)
                + ". Scene prims containing 'quad', 'base_link', or 'foot': "
                + (", ".join(candidates[:30]) if candidates else "(none found)")
            )
        if not self.timeline.is_playing():
            raise RuntimeError("Press Play in Isaac Sim before running this script.")

        self.start_time = self.timeline.get_current_time()
        self.samples = {leg: [] for leg in LEGS}
        self.world_heights = {leg: [] for leg in LEGS}
        self.base_heights = []
        self.base_tilts = []
        self.subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update, name="Quad gait foot height monitor"
        )
        print(
            f"Recording foot heights relative to base_link for {RECORD_SECONDS:.1f} "
            "simulation seconds. Keep the robot walking."
        )
        print(f"  base_link: {self.base.GetPath()}")
        for leg, foot in self.feet.items():
            print(f"  {leg}_Foot: {foot.GetPath()}")
        print(f"  stage up axis: {self.up_axis}")

    def _find_link(self, name):
        candidates = [
            prim for prim in self.stage.Traverse()
            if prim.IsValid() and prim.GetName() == name
        ]
        if not candidates:
            return None

        # Prefer the documented robot root when it exists; otherwise USD-importer
        # nesting can vary, so fall back to the exact link name anywhere in the stage.
        root = str(ROBOT_ROOT_HINT).rstrip("/")
        under_root = [prim for prim in candidates
                      if str(prim.GetPath()).startswith(root + "/")]
        return (under_root or candidates)[0]

    def stop(self):
        if self.subscription is not None:
            self.subscription.unsubscribe()
            self.subscription = None

    def _on_update(self, event):
        if not self.timeline.is_playing():
            return

        sim_time = self.timeline.get_current_time()
        if sim_time - self.start_time >= RECORD_SECONDS:
            self._report()
            return

        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        world_from_base = cache.GetLocalToWorldTransform(self.base)
        base_from_world = world_from_base.GetInverse()
        base_world_position = world_from_base.Transform(Gf.Vec3d(0, 0, 0))
        self.base_heights.append(float(base_world_position[self.world_height_axis]))
        base_up = world_from_base.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        tilt_cos = max(-1.0, min(1.0, float(Gf.Dot(base_up, self.world_up))))
        self.base_tilts.append(math.degrees(math.acos(tilt_cos)))
        for leg, foot in self.feet.items():
            world_position = cache.GetLocalToWorldTransform(foot).Transform(Gf.Vec3d(0, 0, 0))
            base_position = base_from_world.Transform(world_position)
            self.samples[leg].append(float(base_position[2]))
            self.world_heights[leg].append(float(world_position[self.world_height_axis]))

    def _report(self):
        self.stop()

        print("\nFoot link vertical motion (+Z is up):")
        base_ranges = {}
        world_ranges = {}
        for leg in LEGS:
            heights = self.samples[leg]
            if not heights:
                print(f"  {leg}: no samples")
                continue
            low, high = min(heights), max(heights)
            base_ranges[leg] = high - low
            world_heights = self.world_heights[leg]
            world_low, world_high = min(world_heights), max(world_heights)
            world_ranges[leg] = world_high - world_low
            print(
                f"  {leg}: base_link Z {low * 1000:+.1f} to {high * 1000:+.1f} mm "
                f"(travel {base_ranges[leg] * 1000:.1f}); world Z "
                f"{world_low * 1000:+.1f} to {world_high * 1000:+.1f} mm "
                f"(travel {world_ranges[leg] * 1000:.1f}, {len(heights)} samples)"
            )

        if all(leg in base_ranges for leg in LEGS):
            front_base = (base_ranges["FL"] + base_ranges["FR"]) / 2.0
            hind_base = (base_ranges["BL"] + base_ranges["BR"]) / 2.0
            print(
                f"  base_link travel: front {front_base * 1000:.1f} mm; "
                f"hind {hind_base * 1000:.1f} mm; "
                f"difference {(front_base - hind_base) * 1000:+.1f} mm"
            )
        if all(leg in world_ranges for leg in LEGS):
            front_world = (world_ranges["FL"] + world_ranges["FR"]) / 2.0
            hind_world = (world_ranges["BL"] + world_ranges["BR"]) / 2.0
            print(
                f"  world-up travel: front {front_world * 1000:.1f} mm; "
                f"hind {hind_world * 1000:.1f} mm; "
                f"difference {(front_world - hind_world) * 1000:+.1f} mm"
            )
            if max(world_ranges.values()) < 0.001:
                print("  The feet barely moved; confirm the gait was active during recording.")
        if self.base_heights:
            print(
                f"base_link world height: {min(self.base_heights) * 1000:.1f} to "
                f"{max(self.base_heights) * 1000:.1f} mm"
            )
            print(
                f"base_link tilt from upright: {min(self.base_tilts):.2f} to "
                f"{max(self.base_tilts):.2f} deg"
            )


if "quad_foot_height_recorder" in globals():
    quad_foot_height_recorder.stop()
quad_foot_height_recorder = FootHeightRecorder()
