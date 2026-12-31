"""Configure the Isaac Sim ROS 2 Action Graph for the quadruped.

Run in Isaac Sim's Script Editor while the stage is open and paused.
After it reports success, press Ctrl+S to save the stage.

Data flow:
  /joint_command -> ROS2SubscribeJointState -> IsaacArticulationController
  articulation -> ROS2PublishJointState -> /joint_states
  simulation time -> ROS2PublishClock -> /clock
"""

import omni.graph.core as og
import omni.usd
from pxr import Sdf


GRAPH = "/World/ActionGraph"
ROBOT_ROOT = "/World/QuadURDFcad4_0"
ARTICULATION_ROOT = ROBOT_ROOT + "/base_link"

NODE_TYPES = {
    "on_playback_tick": "omni.graph.action.OnPlaybackTick",
    "ros2_context": "isaacsim.ros2.bridge.ROS2Context",
    "read_sim_time": "isaacsim.core.nodes.IsaacReadSimulationTime",
    "subscribe_joint_command": "isaacsim.ros2.bridge.ROS2SubscribeJointState",
    "articulation_controller": "isaacsim.core.nodes.IsaacArticulationController",
    "publish_joint_state": "isaacsim.ros2.bridge.ROS2PublishJointState",
    "publish_clock": "isaacsim.ros2.bridge.ROS2PublishClock",
}


def node(name):
    try:
        result = og.Controller.node(GRAPH + "/" + name)
        return result if result and result.is_valid() else None
    except Exception:
        return None


def create_missing_nodes(report):
    for name, node_type in NODE_TYPES.items():
        if node(name) is not None:
            report.append("already exists: %s" % name)
            continue
        try:
            og.Controller.edit(
                {"graph_path": GRAPH, "evaluator_name": "execution"},
                {og.Controller.Keys.CREATE_NODES: [(name, node_type)]},
            )
            if node(name) is None:
                report.append("ERROR: failed to create %s" % name)
            else:
                report.append("created: %s" % name)
        except Exception as exc:
            report.append("ERROR creating %s: %s" % (name, exc))


def connect(src, dst, report):
    try:
        og.Controller.connect(GRAPH + "/" + src, GRAPH + "/" + dst)
        report.append("linked: %s -> %s" % (src, dst))
    except Exception as exc:
        # A duplicate connection is harmless when this script is rerun.
        report.append("link check: %s -> %s (%s)" % (src, dst, str(exc).splitlines()[0]))


stage = omni.usd.get_context().get_stage()
report = []

if not stage.GetPrimAtPath(ARTICULATION_ROOT).IsValid():
    raise RuntimeError("Articulation root not found: " + ARTICULATION_ROOT)

create_missing_nodes(report)

# Execute the subscriber and controller every simulation tick. The subscriber
# holds the latest ROS command between messages.
for src, dst in (
    ("on_playback_tick.outputs:tick", "subscribe_joint_command.inputs:execIn"),
    ("on_playback_tick.outputs:tick", "articulation_controller.inputs:execIn"),
    ("on_playback_tick.outputs:tick", "publish_joint_state.inputs:execIn"),
    ("on_playback_tick.outputs:tick", "publish_clock.inputs:execIn"),
    ("ros2_context.outputs:context", "subscribe_joint_command.inputs:context"),
    ("ros2_context.outputs:context", "publish_joint_state.inputs:context"),
    ("ros2_context.outputs:context", "publish_clock.inputs:context"),
    ("read_sim_time.outputs:simulationTime", "publish_joint_state.inputs:timeStamp"),
    ("read_sim_time.outputs:simulationTime", "publish_clock.inputs:timeStamp"),
    ("subscribe_joint_command.outputs:jointNames", "articulation_controller.inputs:jointNames"),
    ("subscribe_joint_command.outputs:positionCommand", "articulation_controller.inputs:positionCommand"),
    ("subscribe_joint_command.outputs:velocityCommand", "articulation_controller.inputs:velocityCommand"),
    ("subscribe_joint_command.outputs:effortCommand", "articulation_controller.inputs:effortCommand"),
):
    if node(src.split(".")[0]) is not None and node(dst.split(".")[0]) is not None:
        connect(src, dst, report)

try:
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {og.Controller.Keys.SET_VALUES: [
            ("subscribe_joint_command.inputs:topicName", "joint_command"),
            ("articulation_controller.inputs:robotPath", ARTICULATION_ROOT),
            ("publish_joint_state.inputs:topicName", "joint_states"),
        ]},
    )
    report.append("topics: /joint_command -> /joint_states")
    report.append("articulation target: " + ARTICULATION_ROOT)
except Exception as exc:
    report.append("ERROR setting graph values: %s" % exc)

# targetPrim is a relationship, so set it through the graph API when possible.
for name in ("publish_joint_state",):
    if node(name) is None:
        continue
    try:
        import usdrt
        og.Controller.edit(
            {"graph_path": GRAPH, "evaluator_name": "execution"},
            {og.Controller.Keys.SET_VALUES: [
                (name + ".inputs:targetPrim", [usdrt.Sdf.Path(ARTICULATION_ROOT)]),
            ]},
        )
        report.append(name + " targetPrim set")
    except Exception:
        prim = stage.GetPrimAtPath(GRAPH + "/" + name)
        if prim.IsValid():
            prim.CreateRelationship("inputs:targetPrim", custom=True).SetTargets([
                Sdf.Path(ARTICULATION_ROOT)
            ])
            report.append(name + " targetPrim set via USD")

print("\n========== ROS 2 ACTION GRAPH SETUP ==========")
for line in report:
    print("  ", line)
print("\nNow press Ctrl+S to save the Isaac stage.")
print("Then run gait_node.py and check /joint_command and /joint_states.")
