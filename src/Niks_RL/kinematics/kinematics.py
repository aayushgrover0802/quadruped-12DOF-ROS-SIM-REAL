"""Small URDF FK and numerical IK library for the 12-DOF quadruped.

This file has no ROS or Isaac Sim dependency. All positions are metres in the
URDF base_link frame and all joint angles are radians.
"""

import math
import xml.etree.ElementTree as ET

import numpy as np


LEGS = ("FL", "FR", "BL", "BR")


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    one = 1.0 - c
    return np.array([
        [c + x*x*one, x*y*one - z*s, x*z*one + y*s],
        [y*x*one + z*s, c + y*y*one, y*z*one - x*s],
        [z*x*one - y*s, z*y*one + x*s, c + z*z*one],
    ])


def make_tf(xyz, rpy):
    tf = np.eye(4)
    tf[:3, :3] = rpy_matrix(rpy)
    tf[:3, 3] = xyz
    return tf


class URDFKinematics:
    def __init__(self, urdf_path):
        root = ET.parse(urdf_path).getroot()
        self.joints = {}
        self.child_joint = {}

        for joint in root.findall("joint"):
            origin = joint.find("origin")
            xyz = np.array([float(v) for v in origin.get("xyz", "0 0 0").split()])
            rpy = np.array([float(v) for v in origin.get("rpy", "0 0 0").split()])
            axis_el = joint.find("axis")
            axis = np.array([float(v) for v in axis_el.get("xyz", "1 0 0").split()]) if axis_el is not None else np.array([1.0, 0.0, 0.0])
            limit = joint.find("limit")
            name = joint.get("name")
            self.joints[name] = {
                "name": name,
                "type": joint.get("type"),
                "parent": joint.find("parent").get("link"),
                "child": joint.find("child").get("link"),
                "origin": make_tf(xyz, rpy),
                "axis": axis,
                "lower": float(limit.get("lower", -math.pi)) if limit is not None else -math.pi,
                "upper": float(limit.get("upper", math.pi)) if limit is not None else math.pi,
            }
            self.child_joint[self.joints[name]["child"]] = name

    def chain(self, link_name):
        chain = []
        while link_name in self.child_joint:
            joint_name = self.child_joint[link_name]
            chain.append(joint_name)
            link_name = self.joints[joint_name]["parent"]
        return list(reversed(chain))

    def link_transform(self, link_name, q):
        tf = np.eye(4)
        for joint_name in self.chain(link_name):
            joint = self.joints[joint_name]
            tf = tf @ joint["origin"]
            if joint["type"] in ("revolute", "continuous"):
                tf[:3, :3] = tf[:3, :3] @ axis_angle(joint["axis"], q.get(joint_name, 0.0))
        return tf

    def foot_fk(self, leg, angles):
        names = [leg + "_HipRoll", leg + "_ThighP", leg + "_KneeP"]
        q = dict(zip(names, np.asarray(angles, dtype=float)))
        return self.link_transform(leg + "_Foot", q)[:3, 3]

    def foot_ik(self, leg, target, initial=None, max_iterations=100):
        names = [leg + "_HipRoll", leg + "_ThighP", leg + "_KneeP"]
        q = np.zeros(3) if initial is None else np.asarray(initial, dtype=float).copy()
        lower = np.array([self.joints[name]["lower"] for name in names])
        upper = np.array([self.joints[name]["upper"] for name in names])
        target = np.asarray(target, dtype=float)

        for _ in range(max_iterations):
            current = self.foot_fk(leg, q)
            error = target - current
            if np.linalg.norm(error) < 1e-10:
                break

            jacobian = np.zeros((3, 3))
            step = 1e-6
            for i in range(3):
                trial = q.copy()
                trial[i] += step
                jacobian[:, i] = (self.foot_fk(leg, trial) - current) / step

            update = np.linalg.lstsq(jacobian, error, rcond=None)[0]
            q = np.clip(q + 0.7 * update, lower, upper)

        residual = target - self.foot_fk(leg, q)
        return q, residual
