"""ROS 2 node for the first trot controller.

This node is intentionally thin:
  /cmd_vel -> phase generator -> cycloidal foot targets -> IK -> /joint_command

The gait math remains in phase_generator.py, foot_trajectory.py, and the
kinematics package. Joint positions published here are radians.
"""

import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState


HERE = os.path.dirname(os.path.abspath(__file__))
WORKSPACE_ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WORKSPACE_ROOT, "kinematics"))

from kinematics import LEGS, URDFKinematics  # noqa: E402
from foot_trajectory import cycloid_offset_with_duty  # noqa: E402
from phase_generator import TrotPhaseGenerator  # noqa: E402


JOINT_NAMES = tuple(
    joint
    for leg in LEGS
    for joint in (leg + "_HipRoll", leg + "_ThighP", leg + "_KneeP")
)


class TrotNode(Node):
    def __init__(self):
        super().__init__("gait_node")

        default_urdf = os.path.join(WORKSPACE_ROOT, "urdf", "Quad_with_payload_original_meshes.urdf")
        self.declare_parameter("urdf_path", default_urdf)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("gait_period", 1.0)
        self.declare_parameter("duty_factor", 0.65)
        self.declare_parameter("step_height", 0.02)
        self.declare_parameter("max_step_length", 0.04)
        self.declare_parameter("max_vx", 0.05)
        self.declare_parameter("max_vy", 0.03)
        self.declare_parameter("max_wz", 0.25)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("cmd_deadband", 0.005)

        urdf = self.get_parameter("urdf_path").value
        self.kin = URDFKinematics(urdf)
        self.phase = TrotPhaseGenerator(
            period=self.get_parameter("gait_period").value,
            duty_factor=self.get_parameter("duty_factor").value,
        )

        self.nominal = {
            leg: self.kin.foot_fk(leg, np.zeros(3))
            for leg in LEGS
        }
        self.last_angles = {name: 0.0 for name in JOINT_NAMES}
        self.cmd_ros = np.zeros(3)  # ROS: forward, left, turn-left
        self.last_cmd_time = self.get_clock().now()

        self.command_pub = self.create_publisher(JointState, "/joint_command", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)

        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info("gait_node started; publishing /joint_command in radians")
        self.get_logger().info("URDF: %s" % urdf)

    def on_cmd_vel(self, msg):
        max_vx = float(self.get_parameter("max_vx").value)
        max_vy = float(self.get_parameter("max_vy").value)
        max_wz = float(self.get_parameter("max_wz").value)
        self.cmd_ros[:] = [
            float(np.clip(msg.linear.x, -max_vx, max_vx)),
            float(np.clip(msg.linear.y, -max_vy, max_vy)),
            float(np.clip(msg.angular.z, -max_wz, max_wz)),
        ]
        self.last_cmd_time = self.get_clock().now()

    def current_command(self):
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if age > float(self.get_parameter("cmd_timeout").value):
            return np.zeros(3)
        return self.cmd_ros.copy()

    def step_vector(self, leg, command):
        """Convert body velocity to the foot travel vector for this leg."""
        ros_vx, ros_vy, wz = command
        # ROS: +x forward, +y left. URDF: +x right, +y forward.
        body_vx = -ros_vy
        body_vy = ros_vx
        nominal = self.nominal[leg]
        t_stance = self.phase.duty_factor * self.phase.period
        step = np.array([
            body_vx - wz * nominal[1],
            body_vy + wz * nominal[0],
        ]) * t_stance
        maximum = float(self.get_parameter("max_step_length").value)
        length = np.linalg.norm(step)
        if length > maximum:
            step *= maximum / length
        return step

    def tick(self):
        command = self.current_command()
        leg_phases = self.phase.update(self.dt)
        moving = np.linalg.norm(command) > float(self.get_parameter("cmd_deadband").value)
        targets = {}

        for leg in LEGS:
            if moving:
                state = leg_phases[leg]
                offset = cycloid_offset_with_duty(
                    state.phase,
                    state.in_stance,
                    self.step_vector(leg, command),
                    float(self.get_parameter("step_height").value),
                    self.phase.duty_factor,
                )
                targets[leg] = self.nominal[leg] + offset
            else:
                targets[leg] = self.nominal[leg]

        output = {}
        for leg in LEGS:
            names = [leg + "_HipRoll", leg + "_ThighP", leg + "_KneeP"]
            previous = [self.last_angles[name] for name in names]
            angles, residual = self.kin.foot_ik(leg, targets[leg], initial=previous)
            if np.linalg.norm(residual) > 1e-5:
                self.get_logger().warning(
                    "%s target residual %.3f mm" % (leg, np.linalg.norm(residual) * 1000.0)
                )
            output.update(dict(zip(names, angles)))

        self.last_angles.update(output)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = [float(self.last_angles[name]) for name in JOINT_NAMES]
        self.command_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
