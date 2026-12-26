#!/usr/bin/env bash
set -euo pipefail

if [ $# -lt 1 ]; then
  echo "Usage: ./tools/onboard_urdf.sh <path/to/robot.urdf>"
  exit 1
fi

SRC_URDF="$(realpath "$1")"
SRC_DIR="$(dirname "$SRC_URDF")"
NAME="$(basename "$SRC_URDF" .urdf)"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_URDF="$SRC_DIR/${NAME}_rezero.urdf"
OUT_YAML="$PKG_DIR/config/robots/${NAME}.yaml"

mkdir -p "$PKG_DIR/config/robots"

python3 "$PKG_DIR/tools/onboard_urdf.py" "$SRC_URDF" "$OUT_URDF" "$OUT_YAML"

cd "$PKG_DIR/../.."
colcon build --packages-select QuadPkg --symlink-install

echo ""
echo "Done! Launch with:"
echo "  ros2 launch QuadPkg sim.launch.py urdf_path:=$OUT_URDF params_file:=$OUT_YAML"
