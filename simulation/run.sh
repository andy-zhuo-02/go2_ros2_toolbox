#!/usr/bin/env bash
# Run in the Python 3.12 environment from Isaac Lab's uv sync --extra isaacsim.
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ -n "${ROS_DISTRO:-}" || -n "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "Open a clean shell without sourcing ROS, then activate the Isaac Lab .venv." >&2
    exit 1
fi
if ! command -v python >/dev/null; then
    echo "Activate the Isaac Lab .venv first. See asset/simulation.md." >&2
    exit 1
fi

ros_prefix=$(python - <<'PY'
import sys
from importlib.metadata import PackageNotFoundError, distribution

if sys.version_info[:2] != (3, 12):
    sys.exit("Isaac Sim 6.2 requires Python 3.12. Activate the Isaac Lab .venv.")

# Distribution versions from the Isaac Lab v3.0.0 source checkout's uv.lock.
expected = {
    "isaacsim": "6.2.0.0",
    "isaacsim-ros2": "6.2.0.0",
    "isaaclab": "28.0.0",
    "isaaclab-physx": "8.0.0",
}
for name, required in expected.items():
    try:
        installed = distribution(name).version
    except PackageNotFoundError:
        installed = "missing"
    if installed != required:
        sys.exit(f"Expected {name} {required}, found {installed}. See asset/simulation.md.")

# Kit loads the Python modules after enabling ROS 2. Check files without importing them.
prefix = distribution("isaacsim-ros2").locate_file("isaacsim/exts/isaacsim.ros2.core/jazzy")
for path in ("lib/librmw_fastrtps_cpp.so", "lib/libtf2.so", "rclpy/rclpy/__init__.py",
             "rclpy/tf2_ros/__init__.py", "share/ament_index/resource_index/packages/tf2_ros"):
    if not (prefix / path).is_file():
        sys.exit(f"Incomplete Isaac Sim Jazzy installation. Missing {prefix / path}")
print(prefix)
PY
)

export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export AMENT_PREFIX_PATH="$ros_prefix"
export LD_LIBRARY_PATH="$ros_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec python -m simulation.run "$@"
