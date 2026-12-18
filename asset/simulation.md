# Go2 on Isaac Sim 5.1

[中文](simulation_zh.md) · [Project README](../README.md)

Use the [`humble` branch](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/humble). See the [README](../README.md) for the clone command.

Use **Ubuntu 22.04 x86_64, Isaac Sim 5.1.0, Isaac Lab v2.3.2, Python 3.11 and ROS 2 Humble**. Check [GPU, driver and memory requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html) first. The previous RTX 3060 test applied to the old environment.

The [local runner](../simulation/run.py) replaces the external 4.5 launch script. It runs one Go2 in a small room with walls and obstacles, using the original locomotion policy, keyboard control, RTX lidar and optional front RGB camera. The external simulator's multi-robot setups, scene library, depth and semantic segmentation interfaces are outside this runner's scope.

This 5.x target retains Humble and Isaac Lab 2.x. The [compatibility matrix](https://github.com/isaac-sim/IsaacLab#isaac-sim-compatibility) lists Sim 4.5 for Lab 2.1.x and Sim 6.x for current Lab main. [NVIDIA has ended support for 5.1](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/index.html). Pin the versions below and validate them on the target GPU.

## 1. Set up the simulator

Start a clean Bash shell **at the root of this checkout**. Keep system ROS and old Isaac environments out of this shell, including automatic setup in `~/.bashrc`. The simulator uses the [bundled Python 3.11 Humble libraries](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html). The system ROS installation uses Python 3.10. First launch requires reviewing NVIDIA's license and access to the policy and NVIDIA asset servers.

```bash
conda create -n go2-isaac51 python=3.11 -y
conda activate go2-isaac51
python -m pip install --upgrade pip
python -m pip install 'isaacsim[all,extscache]==5.1.0' --extra-index-url https://pypi.nvidia.com
python -m pip install --upgrade torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
git clone --depth 1 --branch v2.3.2 https://github.com/isaac-sim/IsaacLab.git "$HOME/IsaacLab-2.3.2"
(cd "$HOME/IsaacLab-2.3.2" && ./isaaclab.sh --install none)
python -m simulation.policy
python -m unittest -v simulation.test_policy
bash simulation/run.sh --headless --smoke-test
```

- These commands follow the [Lab v2.3.2 installation guide](https://github.com/isaac-sim/IsaacLab/blob/v2.3.2/docs/source/setup/installation/pip_installation.rst). `--install none` skips optional training frameworks. The core distribution for this tag is `isaaclab 0.54.2`.
- `simulation.policy` fetches and checks the [pinned upstream weights](https://github.com/Zhefan-Xu/isaac-go2-ros2/tree/f201692a5519e6e6ed058637ce93a2f603f016f2/ckpts/unitree_go2). The weights remain with the upstream project. For offline use, place the same file at `simulation/.cache/rough_model_7850.pt`. Its SHA-256 must match [policy.py](../simulation/policy.py).
- CPU tests cover observation layout, a damaged cache and inference. The headless test runs 200 control steps (five simulated seconds). Expect `Smoke test passed` with clouds and images. Leave Nav2 stopped for this test. Add `--no-camera` to reduce GPU load. RTX lidar still needs rendering.

## 2. Build the ROS workspace

Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). In a separate system Bash shell outside Conda, start **at this checkout's root**. Use a fresh workspace to keep hardware build artifacts separate.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-numpy ros-humble-topic-tools \
    ros-humble-pointcloud-to-laserscan ros-humble-slam-toolbox \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rviz2
REPO="$PWD"
mkdir -p "$HOME/go2_sim_ws"
cd "$HOME/go2_sim_ws"
colcon build --base-paths "$REPO"/{go2_core,go2_perception,go2_slam,go2_navigation} \
    --cmake-args -DGO2_SIM_ONLY=ON
source install/setup.bash
cd "$REPO"
python3 -m simulation.check_bridge
```

`GO2_SIM_ONLY=ON` installs the simulation launch files, parameters and RViz configuration. It skips Unitree hardware and video builds. Hardware operation on ROS 2 Humble is untested. The final command uses synthetic data in localhost DDS domain 91 to check time, pose, TF, images, clouds, scan conversion and velocity timeout. Expect four `PASS` lines. A skipped scan check means the converter package is missing.

## 3. Run

**Shell A** starts the simulator from this checkout. Choose the same `ROS_DOMAIN_ID` for both shells and keep it separate from the physical robot. This example uses 42.

```bash
conda activate go2-isaac51
export ROS_DOMAIN_ID=42
bash simulation/run.sh
```

Focus the simulator window. Use W/S to move forward/back, A/D to strafe and Z/C to turn. Holding a movement key takes precedence over ROS input. ROS commands expire after 0.5 seconds of simulation time without a refresh. Use `--headless` without a display.

**Shell B** starts scan conversion, SLAM, Nav2 and RViz. Append `rviz:=false` for a headless session.

```bash
source /opt/ros/humble/setup.bash
source "$HOME/go2_sim_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
ros2 launch go2_core go2_sim_startup.launch.py
```

After the map appears, choose a Nav2 Goal in open space in RViz. Stop shell B before stopping shell A.

## 4. Verify the interfaces

In another system ROS shell, run the following commands one at a time. Expect an advancing clock, scans in `base_link`, a nonempty map, an active navigator and a connected `map → odom → base_link` chain. Stop the last command with Ctrl+C.

```bash
source /opt/ros/humble/setup.bash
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
| `/scan` | `sensor_msgs/LaserScan` | `base_link` |
| `/map` | `nav_msgs/OccupancyGrid` | `map` |
| `/cmd_vel` → `/unitree_go2/cmd_vel` | `geometry_msgs/Twist` | Nav2 → topic_tools → Go2 |

- Isaac timestamps poses, odometry and TF on the same simulation clock. Only SLAM Toolbox publishes `map → odom`. The relay forwards the final Humble Nav2 command so its internal velocity smoother stays connected.
- For missing scans, check `ros2 topic hz /unitree_go2/lidar/point_cloud`. If the cloud is absent, check asset access, [RTX lidar](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_lidar.html) and GPU rendering. Otherwise check `ros2 run tf2_ros tf2_echo base_link unitree_go2/lidar_frame` and the DDS domain in both shells.
- For `rclpy`, `libtf2.so` or Python ABI errors, check shell A for system ROS setup. [run.sh](../simulation/run.sh) sets the bundled Humble library path for the simulator process only.
