#!/usr/bin/env bash
set -euo pipefail

if [ $# -lt 1 ]; then
  echo "Usage: ./src/QuadPkg/tools/make_isaac_scene.sh <path/to/robot_rezero.urdf>"
  exit 1
fi

URDF_PATH="$(realpath "$1")"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ISAAC_PYTHON="${ISAAC_PYTHON:-$HOME/isaac-sim/python.sh}"

# Compute exact spawn_z via FK at zero pose (all joints = 0.0 rad)
# so the lowest foot sits exactly on Z = 0.000 m (the ground plane).
SPAWN_Z=$(python3 - "$PKG_DIR" "$URDF_PATH" <<'PY'
import sys
import numpy as np

pkg_dir, urdf_path = sys.argv[1], sys.argv[2]
sys.path.insert(0, pkg_dir)
from QuadPkg.kinematics.leg_kinematics import QuadKinematics

kin = QuadKinematics(urdf_path)
foot_zs = [leg.fk((0.0, 0.0, 0.0))[2] for leg in kin.legs.values()]
min_z = min(foot_zs)

# Since feet are at Z = min_z (negative) relative to base_link,
# spawning base_link at -min_z puts the lowest foot exactly at Z = 0.0.
print(f"{-min_z:.6f}")
PY
)

echo "Computed exact ground-contact spawn_z = ${SPAWN_Z} m"

"$ISAAC_PYTHON" "$PKG_DIR/tools/make_isaac_scene.py" \
  --urdf "$URDF_PATH" \
  --spawn-z "$SPAWN_Z"
