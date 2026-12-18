# 在 Isaac Sim 6.2 中运行 Go2

[English](simulation.md) · [返回主页](../README_zh.md)

请使用 [`main` 分支](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/main)，克隆命令见 [README](../README_zh.md)。

目标环境为 **Ubuntu 24.04 x86_64、Isaac Sim 6.2.0、Isaac Lab v3.0.0、Python 3.12、ROS 2 Jazzy**。[Lab 3.0 的发布说明](https://github.com/isaac-sim/IsaacLab/releases/tag/v3.0.0)指定了 PyTorch 2.11 与 CUDA 13.0。这里使用上游锁文件安装完整组合。[Isaac Sim 6.2 的 ROS 指南](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_ros.html)提供了 Ubuntu 24.04 + Jazzy 的安装路径。

原指南从外部仓库启动 4.5 仿真。现在用[本仓库的入口](../simulation/run.py)运行一台 Go2，在带墙壁和障碍物的房间里验证行走、建图和导航。保留原行走策略、键盘控制、RTX 点云和前置 RGB。外部项目的多机器人、场景库、深度及语义分割接口不在此入口中。

**硬件限制**　[NVIDIA 的最低配置](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html)列出 RTX 4080、16 GB 显存和 32 GB 内存。RTX 3060 12 GB 低于该配置。建议先运行下文的无相机测试，确认显存和帧率。无界面模式下雷达仍需要 RTX 渲染。

## 1. 安装仿真端

在包含本次改动的仓库根目录打开独立的 Bash 终端，准备好 Git 和 [uv](https://docs.astral.sh/uv/getting-started/installation/)。不要加载系统 ROS、旧 Conda 环境或先前版本的 Isaac Sim。首次启动需阅读 NVIDIA 许可条款，并能访问模型及 NVIDIA 资产服务器。

```bash
git clone --depth 1 --branch v3.0.0 https://github.com/isaac-sim/IsaacLab.git "$HOME/IsaacLab-3.0.0"
(cd "$HOME/IsaacLab-3.0.0" && uv sync --locked --extra isaacsim)
source "$HOME/IsaacLab-3.0.0/.venv/bin/activate"
python -m simulation.policy
python -m unittest -v simulation.test_policy
bash simulation/run.sh --headless --smoke-test --no-camera
bash simulation/run.sh --headless --smoke-test
```

- `uv sync` 根据 [Lab v3.0.0](https://github.com/isaac-sim/IsaacLab/blob/v3.0.0/pyproject.toml) 的锁文件创建独立环境。该标签中核心包的分发版本为 `isaaclab 28.0.0`，启动器按实际分发版本检查。Lab 3 的四元数采用 XYZW 顺序，姿态直接映射到 ROS。
- `simulation.policy` 首次下载并校验[固定提交的 Go2 权重](https://github.com/Zhefan-Xu/isaac-go2-ros2/tree/f201692a5519e6e6ed058637ce93a2f603f016f2/ckpts/unitree_go2)，本地缓存于 `simulation/.cache/rough_model_7850.pt`。权重归上游项目，未打包进本仓库。离线时可手动放到该路径，SHA-256 必须与 [policy.py](../simulation/policy.py) 相同。
- CPU 测试覆盖观测排列、损坏文件和推理结果。两次无界面测试各运行 200 个控制步（5 秒仿真时间），都应出现 `Smoke test passed`。第一次只检查点云和机身姿态，第二次增加 RGB 图像检查。显存不足时可跳过第二次测试，在正常启动命令末尾加 `--no-camera`。

## 2. 构建并独立测试 ROS 端

按[官方说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)安装 Jazzy。另开系统 Bash 终端，从本仓库根目录开始。使用新的工作区以隔离实机与 Humble 的构建缓存。以下两个测试可以在没有 GPU、没有启动 Isaac Sim 的情况下独立运行。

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

`GO2_SIM_ONLY=ON` 只安装仿真 launch、参数和 RViz 配置，不编译 Unitree 运动控制或摄像头程序。ROS 2 Jazzy 实机运行未测试。

| 验证 | 输入和通过条件 |
| --- | --- |
| `simulation.check_bridge` | 本机 DDS 域 91。用合成状态验证时钟、XYZW 位姿、TF、图像、点云、扫描转换和速度超时。应看到四条 `PASS`。 |
| `simulation.check_nav` | 本机 DDS 域 92。自动启动 ROS 栈，以合成房间点云建图，检查 `map → odom`、节点激活、路径规划和速度话题。需要完整的 Jazzy Nav2（已在 1.3.13 验证）。 |

## 3. 运行

**终端 A** 在本仓库根目录启动仿真。仿真端和 ROS 端应使用相同且与实机隔离的 `ROS_DOMAIN_ID`。示例使用 42。

```bash
source "$HOME/IsaacLab-3.0.0/.venv/bin/activate"
export ROS_DOMAIN_ID=42
bash simulation/run.sh
```

仿真窗口获得焦点后，W/S 前进或后退，Z/C 左转或右转。仿真器会忽略横移指令（`linear.y`）。迈步时，里程计测得的机身横向速度仍可能有小幅波动。按键期间优先使用键盘，松开后恢复 ROS 输入。ROS 速度超过 0.5 秒仿真时间未刷新将归零。无显示器可加 `--headless`。

**终端 B** 在系统 ROS 环境启动点云转换、SLAM、Nav2 和 RViz。无显示器可在命令末尾加 `rviz:=false`。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/go2_jazzy_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
ros2 launch go2_core go2_sim_startup.launch.py
```

地图出现后，可用 RViz 的 Nav2 Goal 在空旷处设置目标。结束时先停止终端 B，再停止终端 A。

## 4. 验证接口

另开系统 ROS 终端逐条执行。预期时钟推进，扫描坐标系为 `base_scan`，地图宽高非零，导航节点为 `active`，最终可查到 `map → odom → base_link`。最后一条命令会持续输出，按 Ctrl+C 结束。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /clock --once
ros2 topic echo /scan --once --field header
ros2 topic echo /map --once --field info
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_link
```

| 话题 | 类型 | 坐标系或用途 |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | 40 Hz |
| `/unitree_go2/pose` | `geometry_msgs/PoseStamped` | `odom` |
| `/unitree_go2/odom` | `nav_msgs/Odometry` | `odom → base_link` |
| `/unitree_go2/lidar/point_cloud` | `sensor_msgs/PointCloud2` | `unitree_go2/lidar_frame` |
| `/unitree_go2/front_cam/color_image` | `sensor_msgs/Image` | `unitree_go2/front_cam`, RGB8 |
| `/scan` | `sensor_msgs/LaserScan` | `base_scan` |
| `/map` | `nav_msgs/OccupancyGrid` | `map` |
| `/unitree_go2/cmd_vel` | `geometry_msgs/Twist` | Nav2 → collision_monitor → Go2 |

- Isaac 使用同一仿真时钟发布位姿、里程计与 TF。SLAM Toolbox 单独负责 `map → odom`。`base_scan` 跟随机身的位置与航向，在机身俯仰或侧倾时保持水平。原始点云仍使用雷达坐标系。Nav2 的 MPPI 控制器使用 `DiffDrive` 运动模型，`vy_max=0.0`。速度路径为 `cmd_vel_nav → cmd_vel_smoothed → /unitree_go2/cmd_vel`。
- 若没有 `/scan`，先看 `ros2 topic hz /unitree_go2/lidar/point_cloud`。无点云时检查 NVIDIA 资产访问、[RTX 雷达](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_rtx_lidar.html)和 GPU 渲染。已有点云时检查 `ros2 run tf2_ros tf2_echo base_link unitree_go2/lidar_frame` 及两端的 DDS 域。
- 若出现 `rclpy`、`libtf2.so` 或 Python ABI 错误，检查终端 A 是否加载过系统 ROS。请用 [run.sh](../simulation/run.sh) 启动，它只为当前进程设置内置 Jazzy 的动态库路径。

## 5. 复现演示路线

从默认场景的起点开始，等待地图出现并确认导航节点已激活。在 RViz 中设置一个位于蓝色障碍物后方的目标。录制时使用的目标在 `map` 坐标系下为 `x = 4.65 m`、`y = 1.45 m`、航向 `0.85 rad`。Nav2 自行规划绕行路线。初始地图和步态会影响实际路径。

[演示视频](go2-navigation.mp4)中的蓝线由录制时额外订阅的 `/unitree_go2/odom` 绘制。默认 RViz 配置以箭头显示里程计位姿。可对照[绕障截图](go2-detour.png)和[本次生成的地图](go2-map.png)。

本指南对应 `main` 上的 Isaac Sim 6.2。旧版 Isaac Sim 5.1 的适配工作见 [#48](https://github.com/andy-zhuo-02/go2_ros2_toolbox/pull/48)。
