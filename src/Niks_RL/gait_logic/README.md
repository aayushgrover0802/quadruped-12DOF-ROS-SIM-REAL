# Gait logic

Pure gait math and the first ROS 2 wrapper for the quadruped.

## Pure math test

```bash
cd /home/nikunj/new_quad_ws/gait_logic
python3 test_trot_trajectory.py
```

## Run the ROS 2 node directly

```bash
source /opt/ros/humble/setup.bash
python3 /home/nikunj/new_quad_ws/gait_logic/gait_node.py \
  --ros-args --params-file /home/nikunj/new_quad_ws/gait_logic/gait_params.yaml
```

The node subscribes to `/cmd_vel` and publishes `/joint_command` as a
`sensor_msgs/JointState`. Positions are radians. The Isaac Sim Action Graph
will subscribe to that topic and send the positions to the articulation.

Start with no walking command: the node repeatedly publishes the standing
zero pose. Then send a very small forward command and inspect the foot motion.
# Gait logic

The runtime data flow is:

```text
keyboard_teleop.py -> /cmd_vel -> gait_node.py -> /joint_command
```

`keyboard_teleop.py` is only a teleoperation input. It publishes body
velocity commands:

```text
W/S: forward/backward
A/D: left/right
Q/E: counter-clockwise/clockwise rotation
Space or X: stop
```

`gait_node.py` remains responsible for the trot phase, cycloidal foot
trajectory, inverse kinematics, and joint-position publication. This keeps
`/cmd_vel` useful later with a joystick, navigation stack, or hardware UI.

## Run

In one terminal, start the gait node:

```bash
source /opt/ros/humble/setup.bash
python3 /home/nikunj/new_quad_ws/gait_logic/gait_node.py \
  --ros-args --params-file /home/nikunj/new_quad_ws/gait_logic/gait_params.yaml
```

In another terminal, start the keyboard node and keep that terminal focused:

```bash
source /opt/ros/humble/setup.bash
python3 /home/nikunj/new_quad_ws/gait_logic/keyboard_teleop.py
```

Use small speeds first. The keyboard node stops automatically when no key is
received for a short timeout. You can change the speeds without editing the
file:

```bash
python3 /home/nikunj/new_quad_ws/gait_logic/keyboard_teleop.py \
  --ros-args -p linear_speed:=0.01 -p angular_speed:=0.06
```
