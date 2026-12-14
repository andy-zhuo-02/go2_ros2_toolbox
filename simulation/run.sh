#!/usr/bin/env bash
# Keep Isaac Sim's Python 3.11 ROS libraries local to this process.
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ -n "${ROS_DISTRO:-}" || -n "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "Open a clean shell without sourcing system ROS, then activate the Isaac environment." >&2
    exit 1
fi

bridge_lib=$(python - <<'PY'
import sys
from importlib.metadata import PackageNotFoundError, distribution

if sys.version_info[:2] != (3, 11):
    sys.exit("Isaac Sim 5.1 requires Python 3.11.")
try:
    ros = distribution("isaacsim-ros2")
    lab = distribution("isaaclab")
except PackageNotFoundError as exc:
    sys.exit(f"Missing {exc.name}. Follow asset/simulation.md.")
# The v2.3.2 repository tag installs the core package as 0.54.2.
if ros.version.split(".")[:3] != ["5", "1", "0"] or lab.version != "0.54.2":
    sys.exit(f"Expected Isaac Sim 5.1.0 and Lab v2.3.2. Found isaacsim-ros2 {ros.version}, isaaclab {lab.version}.")
lib = ros.locate_file("isaacsim/exts/isaacsim.ros2.bridge/humble/lib")
if not lib.is_dir():
    sys.exit(f"Missing Humble libraries in {lib}")
print(lib)
PY
)

export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="$bridge_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec python -m simulation.run "$@"
