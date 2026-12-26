# 06 · Isaac Sim

The scene is `src/QuadPkg/isaac/scenes/NewQuad_fixed.usd`. It references the robot asset at
`isaac/robot_usd/QuadURDFcad4_0/QuadRobot_with_payload/QuadRobot_with_payload.usd`
(relative path, so keep that asset folder with the project).

## Run the simulation

1. Isaac Sim → *File → Open* → `isaac/scenes/NewQuad_fixed.usd` → **Play**.
2. Terminal 1:

```bash
ros2 launch QuadPkg sim.launch.py
```
> **Breakdown**
> - Starts only `quad_controller`, following Isaac's `/clock` (`use_sim_time:=true`).
> - Isaac's Action Graph subscribes to `/joint_command` and publishes `/joint_states` + `/clock`.

3. Terminal 2:

```bash
ros2 run QuadPkg teleop
```
> **Breakdown**
> - Keyboard driving. **M/K** do nothing in sim (no hardware_bridge) — that's fine.

4. Optional Terminal 3:

```bash
ros2 run QuadPkg servo_monitor
```
> **Breakdown**
> - In sim there are no `/debug/servo_*` topics, so the table compares `/joint_command` (ctrl°) with
>   `/joint_states` (meas°) directly. Big `err°` in sim = drive stiffness/torque too low or the robot is stuck.

## After changing payload.yaml or the URDF: re-import the robot (one time)

**Important:** `NewQuad_fixed.usd` must use the same re-zeroed URDF that the ROS
controller uses. The current controller model has its zero-pose foot origins about
155 mm below `base_link`, with the front feet at about `Y=+113 mm` and hind feet at
about `Y=-112 mm`. If Isaac reports roughly 133 mm below `base_link` and the feet
shifted about 16 mm forward, the USD contains the old robot geometry. The gait can
still move, but its joint targets describe a different robot; changing `step_height`
will not fix that mismatch.

The measured foot ranges are also in two different frames: `base_link` Z is relative
to the (possibly tilted) robot body, while world Z is relative to the floor. Equal
motion in the body frame does not guarantee equal height above the floor when the
body pitches. First align the Isaac robot model with the controller as below.

```bash
ros2 run QuadPkg export_urdf ~/QuadRobot_with_payload.urdf
```
> **Breakdown**
> - Writes one URDF = robot (zero = standing) + payload boxes, with absolute mesh paths.
> - `~/QuadRobot_with_payload.urdf`: output file in your home folder. Prints total mass + COM.

1. Open `isaac/scenes/NewQuad_fixed.usd`, delete the robot prim `/World/QuadURDFcad4_0`.
2. *File → Import* → the exported URDF. Keep the prim name **QuadURDFcad4_0** (the Action Graph and
   `setup_isaac_scene.py` use that path). "Fix Base Link" **off**; joint drive type **position**.
   Tip: set the importer's output folder to `src/QuadPkg/isaac/robot_usd/` so the new USD lives with the project.
3. *Window → Script Editor → File → Open* → `isaac/scripts/setup_isaac_scene.py` → **Run** (Ctrl+Enter).
   It sets drive stiffness 40 Nm/rad, damping 0.8, torque limit 4 Nm, physics 200 Hz, foot friction,
   equal hip masses, and adds the `/clock` + `/joint_states` publishers. Its report now checks
   the four neutral foot positions against the current URDF; re-import if it reports a model mismatch.
4. *File → Save*.

> Isaac's torque limit (4 Nm) is higher than the real ST3215 (~2.7 Nm @ 11.1 V). If it walks in sim but not
> on the robot, set `MAX_TORQUE_NM = 2.7` in `setup_isaac_scene.py`, re-run it, and save the scene. This
> approximates the real servo's stall-torque limit at 11.1 V; it does not make simulated servos identical
> to the physical ones.

## Compare simulation and the physical robot

The same ROS gait controller and `config/quad_params.yaml` are used in both modes. The motion should be
similar, not exactly identical: real servos have backlash, voltage-dependent torque/speed, latency, and
calibration errors; Isaac uses idealized joint drives, contacts, and rigid-body physics. The Isaac drive
torque limit is 4 Nm by default; 2.7 Nm is a closer approximation to an ST3215 at 11.1 V.

Compare runs **sequentially**, not on the same ROS domain at the same time. Both Isaac and the hardware
bridge can publish `/joint_states`; cross-connecting them can make the controller use feedback from the
wrong robot. Stop the ROS nodes and close Isaac before switching modes, or configure and verify a different
`ROS_DOMAIN_ID` for the two processes.

1. Confirm the physical payload matches `config/payload.yaml` (mass and location). Your current local file
   has the Jetson payload disabled; enable it only if that mass is actually on the robot. After changing
   YAML, rebuild and source the workspace, then re-export/re-import the payload URDF into Isaac.
2. For simulation, open `NewQuad_fixed.usd`, press Play, and start `sim.launch.py`, `servo_monitor`, and
   teleop. Test standing first, then use a small straight command (for example 0.05 m/s forward for a few
   seconds). Save the monitor/foot-height results.
3. Stop teleop and the launch process; close Isaac so its ROS graph is no longer active.
4. For hardware, physically support the robot with its feet just clear of the floor for the first check.
   Run `servo_tool scan` and `servo_tool read`, then start `robot.launch.py` with the ESP32 connected.
   Motors default to OFF. Open `servo_monitor`, press **M** to enable and reach stand, and check errors
   before testing any walking motion. Keep a person ready to support the robot; **K** disables torque and
   the robot can go limp.
5. Put it on a clear, level surface, support it lightly, and repeat the same small forward speed and
   duration. Use **SPACE** to stop. Compare `/joint_command` with `/joint_states` in both runs; on hardware,
   also compare `/debug/servo_command` with `/debug/servo_feedback`.

If the real robot lags or takes shorter steps, that is a sim-to-reality difference to diagnose—not proof
that a second gait controller should be written. First check servo calibration, battery voltage, command
tracking, payload, and contact/friction. Do not copy servo tick offsets into the URDF or tune the gait
until those match.

## Sim-specific checks

```bash
ros2 run QuadPkg diagnose
```
> **Breakdown**
> - Prints whether `/clock` is ticking and the sim-time/real-time ratio (Isaac often runs at 0.3–0.8×),
>   that exactly one node publishes `/joint_command`, and per-joint tracking error.

| Symptom in sim | Likely cause |
|---|---|
| controller stuck in `STARTUP`, no movement | `/clock` missing → re-run `setup_isaac_scene.py`, or launch with `use_sim_time:=false` |
| robot explodes / flies on Play | robot imported with "Fix Base Link" or a self-colliding pose; re-import |
| legs bounce / oscillate | drive damping too low → re-run `setup_isaac_scene.py` |
| robot sinks / knees buckle | drive stiffness/torque too low or payload too heavy for the set limit |
| walks on the spot | foot friction too low or `step_height` too small; `diagnose` errors > 0.15 rad = drive too weak |
