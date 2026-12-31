# new_quad_ws

A clean workspace for understanding and building a quadruped standing pose in Isaac Sim.

## First milestone

Make one static pose that satisfies:

1. all four feet touch a level floor;
2. the body is level;
3. the legs are not near their joint limits;
4. the vertical projection of the whole-robot COM lies inside the four-foot support rectangle.

The intended order is:

```text
choose foot contacts -> solve IK -> send 12 joint positions -> verify contacts -> check COM
```

COM is a stability check, not the IK solver.

## Current contents

- `config/standing_pose.yaml`: the first simple stance targets.
- `isaac/standing_pose_check.py`: Isaac Sim Script Editor utility. It reports link masses, whole-robot COM, foot positions, support margins, and draws a red COM marker.
- `urdf/`: place the new robot URDF and meshes here.

## Isaac Sim steps

1. Create or import the new robot URDF into a blank Isaac Sim stage.
2. Make sure the robot has a `base_link` and four foot links named `FL_Foot`, `FR_Foot`, `BL_Foot`, and `BR_Foot`.
3. Set the robot base initially above the floor and keep the body level.
4. Set the twelve joint position targets to the candidate standing pose.
5. Press Play briefly, then pause.
6. Open `isaac/standing_pose_check.py` in `Window -> Script Editor` and run it.
7. Keep adjusting the pose until the report says the COM is inside the support rectangle and all feet have similar world height.

Start with a symmetric stance. Do not tune walking yet.

## Important coordinate convention

This project uses:

- `+X`: robot right
- `+Y`: robot forward
- `+Z`: up

The COM reported in `base_link` is relative to the origin of `base_link`. The world COM is the same point after applying the base position and orientation in the stage.
