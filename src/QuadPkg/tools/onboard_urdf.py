#!/usr/bin/env python3
"""
onboard_urdf.py -- normalize, auto-size, and re-zero any 12-DOF quadruped URDF.

Usage:
    python3 tools/onboard_urdf.py <src.urdf> <out_rezero.urdf> <out_params.yaml>
"""
import argparse
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

import numpy as np

PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, PKG_DIR)
from QuadPkg.kinematics.leg_kinematics import QuadKinematics  # noqa: E402


def parse_vec(attr, default=(0.0, 0.0, 0.0)):
    if not attr:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in attr.split()], dtype=float)


def rotate_vec_z90(v):
    """Rotate a 3D vector by +90 deg around Z: (x, y, z) -> (-y, x, z)."""
    return np.array([-v[1], v[0], v[2]], dtype=float)


def rotate_urdf_x_to_y_forward(root, chains):
    """If HipRoll axis is along X (ROS X-forward), rotate torso frame +90 deg around Z."""
    axis_el = chains[0][0][0].find("axis")
    hip_axis = parse_vec(axis_el.attrib.get("xyz") if axis_el is not None else None, (1, 0, 0))
    if abs(hip_axis[0]) <= 0.9:
        return  # already Y-forward

    print("      Detected X-forward URDF (HipRoll axis along X); rotating torso frame +90° around Z ...")

    all_links = {el.attrib["name"] for el in root.findall("link")}
    all_children = {j.find("child").attrib["link"] for j in root.findall("joint")}
    roots = [l for l in all_links if l not in all_children]
    base_links = {roots[0]} if roots else set()

    for chain, _ in chains:
        j0 = chain[0]
        orig = j0.find("origin")
        if orig is None:
            orig = ET.SubElement(j0, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        xyz = rotate_vec_z90(parse_vec(orig.attrib.get("xyz")))
        orig.attrib["xyz"] = f"{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}"
        rpy = parse_vec(orig.attrib.get("rpy"))
        rpy[2] += np.pi / 2.0
        orig.attrib["rpy"] = f"{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"

    for link in root.findall("link"):
        if link.attrib["name"] not in base_links:
            continue
        for tag in ("visual", "collision", "inertial"):
            for el in link.findall(tag):
                orig = el.find("origin")
                if orig is None:
                    orig = ET.SubElement(el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
                xyz = rotate_vec_z90(parse_vec(orig.attrib.get("xyz")))
                orig.attrib["xyz"] = f"{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}"
                rpy = parse_vec(orig.attrib.get("rpy"))
                rpy[2] += np.pi / 2.0
                orig.attrib["rpy"] = f"{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"


def find_mesh_dir(urdf_dir):
    """Find a meshes/ (or *_meshes/) directory sitting next to the URDF."""
    candidates = []
    for entry in os.listdir(urdf_dir):
        full = os.path.join(urdf_dir, entry)
        if os.path.isdir(full) and (entry.lower() == "meshes" or entry.lower().endswith("_meshes")):
            candidates.append(full)
    if not candidates:
        return None
    for c in candidates:
        if os.path.basename(c).lower() == "meshes":
            return c
    return candidates[0]


def fix_mesh_paths(root, src_urdf):
    """Rewrite <mesh filename="..."> to absolute paths inside the sibling meshes/ folder."""
    urdf_dir = os.path.dirname(os.path.abspath(src_urdf))
    mesh_dir = find_mesh_dir(urdf_dir)
    if mesh_dir is None:
        print(f"      [warn] No sibling meshes/ or *_meshes/ folder found in {urdf_dir}; leaving mesh paths as-is.")
        return

    updated = 0
    for mesh_el in root.findall(".//mesh"):
        fname = mesh_el.attrib.get("filename", "")
        if not fname:
            continue
        basename = os.path.basename(fname)
        candidate = os.path.join(mesh_dir, basename)
        if os.path.exists(candidate):
            mesh_el.attrib["filename"] = f"file://{os.path.abspath(candidate)}"
            updated += 1
        else:
            print(f"      [warn] Mesh '{basename}' not found in {mesh_dir}; leaving '{fname}' unchanged.")

    print(f"      Fixed {updated} mesh path(s) using {mesh_dir}")


def find_leg_chains(root):
    """Find 4 revolute chains of length 3 branching from the torso."""
    joints_by_parent = defaultdict(list)
    all_children = set()
    all_links = {el.attrib["name"] for el in root.findall("link")}

    for j in root.findall("joint"):
        p = j.find("parent").attrib["link"]
        c = j.find("child").attrib["link"]
        joints_by_parent[p].append(j)
        all_children.add(c)

    roots = [l for l in all_links if l not in all_children]
    if not roots:
        raise RuntimeError("Could not find root link in URDF.")
    base_link = roots[0]

    start_links = [base_link]
    stack = [base_link]
    while stack:
        cur = stack.pop()
        for j in joints_by_parent[cur]:
            if j.attrib.get("type") == "fixed":
                nxt = j.find("child").attrib["link"]
                start_links.append(nxt)
                stack.append(nxt)

    chains = []
    for sl in start_links:
        for j1 in joints_by_parent[sl]:
            if j1.attrib.get("type") not in ("revolute", "continuous"):
                continue
            chain = [j1]
            cur = j1.find("child").attrib["link"]
            while True:
                revs = [
                    j for j in joints_by_parent[cur]
                    if j.attrib.get("type") in ("revolute", "continuous")
                ]
                if not revs:
                    break
                chain.append(revs[0])
                cur = revs[0].find("child").attrib["link"]
            if len(chain) == 3:
                foot_link = cur
                for jf in joints_by_parent[cur]:
                    if jf.attrib.get("type") == "fixed":
                        foot_link = jf.find("child").attrib["link"]
                        break
                chains.append((chain, foot_link))

    if len(chains) != 4:
        raise RuntimeError(f"Expected 4 leg chains of 3 revolute joints, found {len(chains)}.")
    return chains, joints_by_parent


def classify_corners(chains):
    """Map the 4 leg chains to FL, FR, BL, BR using hip (x, y) signs (Y-forward, X-right)."""
    hip_positions = []
    for chain, foot_link in chains:
        origin = chain[0].find("origin")
        xyz = parse_vec(origin.attrib.get("xyz") if origin is not None else None)
        hip_positions.append((xyz, chain, foot_link))

    hip_positions.sort(key=lambda item: item[0][1], reverse=True)
    front = sorted(hip_positions[:2], key=lambda item: item[0][0])
    back = sorted(hip_positions[2:], key=lambda item: item[0][0])

    return {
        "FL": (front[0][1], front[0][2]),
        "FR": (front[1][1], front[1][2]),
        "BL": (back[0][1], back[0][2]),
        "BR": (back[1][1], back[1][2]),
    }


def normalize_urdf(src_urdf, tmp_urdf):
    tree = ET.parse(src_urdf)
    root = tree.getroot()

    fix_mesh_paths(root, src_urdf)

    chains, _ = find_leg_chains(root)
    rotate_urdf_x_to_y_forward(root, chains)
    mapped = classify_corners(chains)

    role_names = ["HipRoll", "ThighP", "KneeP"]
    total_leg_len = 0.0
    missing_feet = []

    for corner, (chain, foot_link) in mapped.items():
        for idx, j in enumerate(chain):
            new_jname = f"{corner}_{role_names[idx]}"
            j.attrib["name"] = new_jname

            if idx in (1, 2):  # ThighP, KneeP
                lim = j.find("limit")
                if lim is None:
                    lim = ET.SubElement(j, "limit", {"effort": "30", "velocity": "10"})
                if idx == 1:
                    lim.attrib["lower"] = "-1.5708"
                    lim.attrib["upper"] = "3.4907"
                else:
                    lim.attrib["lower"] = "-3.0"
                    lim.attrib["upper"] = "3.0"

        knee_origin = chain[2].find("origin")
        if knee_origin is not None:
            total_leg_len += np.linalg.norm(parse_vec(knee_origin.attrib.get("xyz")))

        knee_child = chain[2].find("child").attrib["link"]
        has_foot_joint = False
        for jf in root.findall("joint"):
            if jf.attrib.get("type") == "fixed" and jf.find("parent").attrib["link"] == knee_child:
                foot_origin = jf.find("origin")
                if foot_origin is not None:
                    total_leg_len += np.linalg.norm(parse_vec(foot_origin.attrib.get("xyz")))
                has_foot_joint = True
                break

        if not has_foot_joint:
            missing_feet.append(f"{corner} (calf link: '{knee_child}')")
            continue

        new_foot_name = f"{corner}_Foot"
        if foot_link != new_foot_name:
            for l in root.findall("link"):
                if l.attrib.get("name") == foot_link:
                    l.attrib["name"] = new_foot_name
            for j in root.findall("joint"):
                p = j.find("parent")
                c = j.find("child")
                if p is not None and p.attrib.get("link") == foot_link:
                    p.attrib["link"] = new_foot_name
                if c is not None and c.attrib.get("link") == foot_link:
                    c.attrib["link"] = new_foot_name

    if missing_feet:
        joined = ", ".join(missing_feet)
        print(
            f"\n[ERROR] Refusing to proceed: missing trailing fixed foot joint on leg(s): {joined}.\n"
            f"        Each leg must end with a fixed joint from the calf link to a foot link with a non-zero origin offset.\n",
            file=sys.stderr,
        )
        sys.exit(1)

    avg_leg_len = total_leg_len / 4.0
    tree.write(tmp_urdf, encoding="utf-8", xml_declaration=True)
    return avg_leg_len


def pick_stand_height(norm_urdf, avg_leg_len):
    kin = QuadKinematics(norm_urdf)
    candidates = [round(avg_leg_len * frac, 3) for frac in (0.65, 0.70, 0.60, 0.75, 0.55)]
    for h in candidates:
        targets = {
            n: np.array([leg.neutral_foot[0], leg.neutral_foot[1], -h])
            for n, leg in kin.legs.items()
        }
        _, bad = kin.solve(targets)
        if not bad:
            return h
    raise RuntimeError(f"No reachable standing height found in {candidates} for {norm_urdf}")


def write_params_yaml(out_yaml, stand_height, sit_height):
    content = f"""quad_controller:
  ros__parameters:
    rate_hz: 50.0
    cmd_timeout: 0.5
    startup_wait: 3.0

    # auto-generated body pose
    stand_height: {stand_height:.3f}
    sit_height: {sit_height:.3f}
    stance_x_extra: 0.0
    height_transition_time: 2.5
    startup_time: 3.0
    start_mode: "stand"

    # trot
    gait_period: 1.0
    duty_factor: 0.65
    step_height: 0.025
    max_step_length: 0.06

    # limits
    max_vx: 0.10
    max_vy: 0.04
    max_wz: 0.30
    max_lin_accel: 0.3
    max_ang_accel: 1.5
    cmd_deadband: 0.02

    knee_lead: 0.0
"""
    os.makedirs(os.path.dirname(out_yaml), exist_ok=True)
    with open(out_yaml, "w", encoding="utf-8") as f:
        f.write(content)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", help="Input raw quadruped URDF")
    ap.add_argument("dst_urdf", help="Output re-zeroed URDF")
    ap.add_argument("dst_yaml", help="Output robot YAML params")
    a = ap.parse_args()

    tmp_urdf = a.dst_urdf + ".norm_tmp.urdf"
    try:
        print(f"[1/3] Normalizing joint names, limits, and mesh paths from {a.src} ...")
        avg_leg_len = normalize_urdf(a.src, tmp_urdf)
        print(f"      Estimated straight-leg length: {avg_leg_len:.3f} m")

        print("[2/3] Finding reachable standing height via IK ...")
        stand_h = pick_stand_height(tmp_urdf, avg_leg_len)
        sit_h = round(stand_h * 0.65, 3)
        print(f"      Selected stand_height={stand_h:.3f} m, sit_height={sit_h:.3f} m")

        print("[3/3] Calling tools/rezero_urdf.py ...")
        rezero_script = os.path.join(os.path.dirname(__file__), "rezero_urdf.py")
        subprocess.run(
            [
                sys.executable,
                rezero_script,
                tmp_urdf,
                a.dst_urdf,
                "--stand-height",
                str(stand_h),
                "--y-shift",
                "0.0",
            ],
            check=True,
        )

        write_params_yaml(a.dst_yaml, stand_h, sit_h)
        print(f"Wrote {a.dst_urdf} and {a.dst_yaml}")
    finally:
        if os.path.exists(tmp_urdf):
            os.remove(tmp_urdf)


if __name__ == "__main__":
    main()