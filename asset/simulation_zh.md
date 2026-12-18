# 在 Isaac Sim 5.1 中运行 Go2

[English](simulation.md) · [返回主页](../README_zh.md)

请使用 [`humble` 分支](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/humble)，克隆命令见 [README](../README_zh.md)。

本指南面向 **Ubuntu 22.04 x86_64、Isaac Sim 5.1.0、Isaac Lab v2.3.2、Python 3.11 和 ROS 2 Humble**。请先核对 [GPU、驱动和内存要求](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html)。旧版在 RTX 3060 上的测试结果只适用于旧环境。

原指南从外部仓库启动 4.5 仿真。现在用[本仓库的入口](../simulation/run.py)运行一台 Go2，在带墙壁和障碍物的房间里验证行走、建图和导航。保留原行走策略、键盘控制、RTX 点云和前置 RGB。外部项目的多机器人、场景库、深度及语义分割接口不在此入口中。

选择 5.1 是为了保留 Humble 和 Isaac Lab 2.x。[官方兼容表](https://github.com/isaac-sim/IsaacLab#isaac-sim-compatibility)列出了可用组合。Lab 2.1.x 仅支持 Sim 4.5，Lab 主分支已经转向 6.x。[NVIDIA 已停止维护 5.1](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/index.html)。请固定以下版本，并在目标机器完成验证。

## 1. 安装并检查仿真端

在**包含此版本的仓库根目录**打开一个干净的 Bash 终端。不要加载系统 ROS 或旧的 Isaac Sim 环境。如果 `~/.bashrc` 自动加载了 ROS，可先打开干净的终端再激活 Conda。仿真使用 [Isaac Sim 自带的 Python 3.11 版 Humble](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)，系统 ROS 使用 Python 3.10。首次启动需阅读 NVIDIA 许可条款，并能访问模型及 NVIDIA 资产服务器。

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

- 安装步骤参考 [Lab v2.3.2 安装文档](https://github.com/isaac-sim/IsaacLab/blob/v2.3.2/docs/source/setup/installation/pip_installation.rst)。`--install none` 跳过额外训练框架。该标签的 `isaaclab` 核心包版本是 `0.54.2`。
- `simulation.policy` 首次下载并校验[固定提交的 Go2 权重](https://github.com/Zhefan-Xu/isaac-go2-ros2/tree/f201692a5519e6e6ed058637ce93a2f603f016f2/ckpts/unitree_go2)，本地缓存于 `simulation/.cache/rough_model_7850.pt`。权重归上游项目，未打包进本仓库。离线时可手动放到该路径，SHA-256 必须与 [policy.py](../simulation/policy.py) 相同。
- CPU 测试覆盖观测排列、损坏文件和推理结果。无界面测试运行 200 个控制步（5 秒仿真时间），应出现 `Smoke test passed`，并有点云和图像输出。此时不需要启动 Nav2。显存不足时可加 `--no-camera`，RTX 雷达仍需 GPU 渲染。

## 2. 构建 ROS 工作区

按照[官方说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)安装 Humble。另开系统 Bash 终端，退出 Conda，从**本仓库根目录**开始。建议单独使用一个新的工作区，避免混用实机构建缓存。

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

`GO2_SIM_ONLY=ON` 只安装仿真 launch、参数和 RViz 配置，不编译 Unitree 运动控制或摄像头程序。ROS 2 Humble 实机运行未测试。最后一条命令使用独立的本机 DDS 域 91 和合成数据，核对时钟、位姿、TF、图像、点云、激光扫描及速度超时。完整安装后应看到四条 `PASS`，若提示跳过扫描测试，请检查点云转换包。

## 3. 运行

**终端 A** 在本仓库根目录启动仿真。仿真端和 ROS 端应使用相同且与实机隔离的 `ROS_DOMAIN_ID`。示例使用 42。

```bash
conda activate go2-isaac51
export ROS_DOMAIN_ID=42
bash simulation/run.sh
```

仿真窗口获得焦点后，W/S 前进或后退，A/D 向左或向右平移，Z/C 左转或右转。按键期间优先使用键盘，松开后恢复 ROS 输入。ROS 速度超过 0.5 秒仿真时间未刷新将归零。无显示器可加 `--headless`。

**终端 B** 在系统 ROS 环境启动点云转换、SLAM、Nav2 和 RViz。无显示器可在命令末尾加 `rviz:=false`。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/go2_sim_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
ros2 launch go2_core go2_sim_startup.launch.py
```

地图出现后，可用 RViz 的 Nav2 Goal 在空旷处设置目标。结束时先停止终端 B，再停止终端 A。

## 4. 验证接口

另开系统 ROS 终端逐条执行。预期时钟推进，扫描坐标系为 `base_link`，地图宽高非零，导航节点为 `active`，最终可查到 `map → odom → base_link`。最后一条命令会持续输出，按 Ctrl+C 结束。

```bash
source /opt/ros/humble/setup.bash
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
| `/scan` | `sensor_msgs/LaserScan` | `base_link` |
| `/map` | `nav_msgs/OccupancyGrid` | `map` |
| `/cmd_vel` → `/unitree_go2/cmd_vel` | `geometry_msgs/Twist` | Nav2 → topic_tools → Go2 |

- Isaac 使用同一仿真时钟发布位姿、里程计与 TF。SLAM Toolbox 单独负责 `map → odom`。导航端只转发 Humble Nav2 的最终速度，避免干扰内部速度平滑器。
- 若没有 `/scan`，先看 `ros2 topic hz /unitree_go2/lidar/point_cloud`。无点云时检查 NVIDIA 资产访问、[RTX 雷达](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_lidar.html)和 GPU 渲染。已有点云时检查 `ros2 run tf2_ros tf2_echo base_link unitree_go2/lidar_frame` 及两端的 DDS 域。
- 若出现 `rclpy`、`libtf2.so` 或 Python ABI 错误，检查终端 A 是否加载过系统 ROS。请用 [run.sh](../simulation/run.sh) 启动，它只为当前进程设置内置 Humble 的动态库路径。
