# Go2 on Isaac Sim 6.2

[中文](simulation_zh.md) · [Project README](../README.md)

Use the [`main` branch](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/main). See the [README](../README.md) for the clone command.

Target **Ubuntu 24.04 x86_64, Isaac Sim 6.2.0, Isaac Lab v3.0.0, Python 3.12 and ROS 2 Jazzy**. The [Lab 3.0 release](https://github.com/isaac-sim/IsaacLab/releases/tag/v3.0.0) targets PyTorch 2.11 with CUDA 13.0. Install the combination from its lockfile. The [Isaac Sim 6.2 ROS guide](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_ros.html) covers Ubuntu 24.04 with Jazzy.

The [local runner](../simulation/run.py) replaces the external 4.5 launch script. It runs one Go2 in a small room with walls and obstacles, using the original locomotion policy, keyboard control, RTX lidar and optional front RGB camera. The external simulator's multi-robot setups, scene library, depth and semantic segmentation interfaces are outside this runner's scope.

**Hardware** — [NVIDIA's minimum specifications](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html) list an RTX 4080, 16 GB VRAM and 32 GB RAM. The RTX 3060 12 GB is below this target. Try the camera-disabled test first on such machines. RTX lidar still needs rendering in headless mode.

## 1. Set up the simulator

Open a clean Bash shell at the root of this checkout with Git and [uv](https://docs.astral.sh/uv/getting-started/installation/) installed. Keep system ROS, old Conda environments and previous Isaac Sim installations out of this shell. First launch requires reviewing NVIDIA's license and access to the model and NVIDIA asset servers.

```bash
git clone --depth 1 --branch v3.0.0 https://github.com/isaac-sim/IsaacLab.git "$HOME/IsaacLab-3.0.0"
(cd "$HOME/IsaacLab-3.0.0" && uv sync --locked --extra isaacsim)
source "$HOME/IsaacLab-3.0.0/.venv/bin/activate"
python -m simulation.policy
python -m unittest -v simulation.test_policy
bash simulation/run.sh --headless --smoke-test --no-camera
bash simulation/run.sh --headless --smoke-test
```

- `uv sync` creates a dedicated environment from the [Lab v3.0.0 checkout](https://github.com/isaac-sim/IsaacLab/blob/v3.0.0/pyproject.toml). This tag installs the core distribution as `isaaclab 28.0.0`. The runner checks package versions. Lab 3 uses XYZW quaternion order, which maps directly to ROS.
- `simulation.policy` fetches and checks the [pinned upstream weights](https://github.com/Zhefan-Xu/isaac-go2-ros2/tree/f201692a5519e6e6ed058637ce93a2f603f016f2/ckpts/unitree_go2). The weights remain with the upstream project. For offline use, place the same file at `simulation/.cache/rough_model_7850.pt`. Its SHA-256 must match [policy.py](../simulation/policy.py).
- CPU tests cover observation layout, a damaged cache and inference. Both headless tests run 200 control steps (five simulated seconds). Expect `Smoke test passed` after each. The first checks clouds and body pose. The second adds RGB. On memory-constrained GPUs, skip the second run and append `--no-camera` to the normal launch command.

## 2. Build and test the ROS workspace independently

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Open another system Bash shell at the repository root. Use a clean workspace to isolate hardware and Humble build caches. Both tests below can run without a GPU or an Isaac Sim process.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-numpy ros-jazzy-ros-base \
    ros-jazzy-pointcloud-to-laserscan ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-rviz2
REPO="$PWD"
mkdir -p "$HOME/go2_jazzy_ws"
cd "$HOME/go2_jazzy_ws"
colcon build --base-paths "$REPO"/{go2_core,go2_perception,go2_slam,go2_navigation} \
    --cmake-args -DGO2_SIM_ONLY=ON
source install/setup.bash
cd "$REPO"
python3 -m simulation.check_bridge
python3 -m simulation.check_nav
```

`GO2_SIM_ONLY=ON` installs the simulation launch files, parameters and RViz configuration. It skips Unitree hardware and video builds. Hardware operation on ROS 2 Jazzy is untested.

| Check | Inputs and expected results |
| --- | --- |
| `simulation.check_bridge` | Localhost DDS domain 91. Synthetic states check the clock, XYZW pose, TF, images, clouds, scans and velocity expiry. Expect four `PASS` lines. |
| `simulation.check_nav` | Localhost DDS domain 92. Start the ROS stack, map a synthetic room and verify `map → odom`, active nodes, path planning and command topics. Requires the full Jazzy Nav2 stack (tested with 1.3.13). |

## 3. Run

**Shell A** starts the simulator from this checkout. Choose the same `ROS_DOMAIN_ID` for both shells and keep it separate from the physical robot. This example uses 42.

```bash
source "$HOME/IsaacLab-3.0.0/.venv/bin/activate"
export ROS_DOMAIN_ID=42
bash simulation/run.sh
```

Focus the simulator window. Use W/S to walk forward or backward and Z/C to turn left or right. The simulator ignores lateral velocity commands (`linear.y`). The measured body velocity can still include sideways motion during a step. Holding a movement key takes precedence over ROS input. ROS commands expire after 0.5 seconds of simulation time without a refresh. Use `--headless` without a display.

**Shell B** starts scan conversion, SLAM, Nav2 and RViz. Append `rviz:=false` for a headless session.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/go2_jazzy_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
ros2 launch go2_core go2_sim_startup.launch.py
```

After the map appears, choose a Nav2 Goal in open space in RViz. Stop shell B before stopping shell A.

## 4. Verify the interfaces

In another system ROS shell, run the following commands one at a time. Expect an advancing clock, scans in `base_scan`, a nonempty map, an active navigator and a connected `map → odom → base_link` chain. Stop the last command with Ctrl+C.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /clock --once
ros2 topic echo /scan --once --field header
ros2 topic echo /map --once --field info
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_link
```

| Topic | Type | Frame or purpose |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | 40 Hz |
| `/unitree_go2/pose` | `geometry_msgs/PoseStamped` | `odom` |
| `/unitree_go2/odom` | `nav_msgs/Odometry` | `odom → base_link` |
| `/unitree_go2/lidar/point_cloud` | `sensor_msgs/PointCloud2` | `unitree_go2/lidar_frame` |
| `/unitree_go2/front_cam/color_image` | `sensor_msgs/Image` | `unitree_go2/front_cam`, RGB8 |
| `/scan` | `sensor_msgs/LaserScan` | `base_scan` |
| `/map` | `nav_msgs/OccupancyGrid` | `map` |
| `/unitree_go2/cmd_vel` | `geometry_msgs/Twist` | Nav2 → collision_monitor → Go2 |

- Isaac timestamps poses, odometry and TF on the same simulation clock. Only SLAM Toolbox publishes `map → odom`. The `base_scan` frame follows the body position and yaw while remaining level during roll and pitch. The raw cloud stays in the lidar frame. Nav2 uses MPPI with the `DiffDrive` motion model and `vy_max=0.0`. Commands follow `cmd_vel_nav → cmd_vel_smoothed → /unitree_go2/cmd_vel`.
- For missing scans, check `ros2 topic hz /unitree_go2/lidar/point_cloud`. If the cloud is absent, check asset access, [RTX lidar](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_rtx_lidar.html) and GPU rendering. Otherwise check `ros2 run tf2_ros tf2_echo base_link unitree_go2/lidar_frame` and the DDS domain in both shells.
- For `rclpy`, `libtf2.so` or Python ABI errors, check shell A for system ROS setup. [run.sh](../simulation/run.sh) sets the bundled Jazzy library path for the simulator process only.

## 5. Reproduce the demo route

Start in the default scene and wait for the map and an active navigator. Set one goal in RViz beyond the blue obstacle. The recording uses `x = 4.65 m`, `y = 1.45 m` and yaw `0.85 rad` in the `map` frame. Nav2 plans the detour. The exact path can vary with the initial map and gait.

The blue trail in the [recording](go2-navigation.mp4) comes from an additional subscriber to `/unitree_go2/odom`. The default RViz configuration displays odometry as arrows. Compare the [detour screenshot](go2-detour.png) and [resulting map](go2-map.png).

This guide covers Isaac Sim 6.2 on `main`. See [#48](https://github.com/andy-zhuo-02/go2_ros2_toolbox/pull/48) for the earlier Isaac Sim 5.1 work.
