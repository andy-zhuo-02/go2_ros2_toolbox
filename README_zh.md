# Go2 ROS2 Toolbox（中文说明）

[English](./README.md)

[![Hardware · Foxy](https://img.shields.io/badge/Hardware-Foxy-green.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/foxy/asset/real_world_zh.md)
[![Isaac Sim 5.1.0 · ROS 2 Humble](https://img.shields.io/badge/Isaac%20Sim%205.1.0-ROS%202%20Humble-3572a5.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation_zh.md)
[![Isaac Sim 6.2.0 · ROS 2 Jazzy](https://img.shields.io/badge/Isaac%20Sim%206.2.0-ROS%202%20Jazzy-76b900.svg)](./asset/simulation_zh.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

## Go2 EDU 实机建图与导航 · ROS 2 Foxy

![Go2 在实地障碍场中行走，画面同时展示场地俯视图、RViz 和工作站视角](./asset/demo.gif)

左侧俯视图展示了场地中围挡、立柱和箱体的布局。右上角是 RViz 地图，右下角是工作站视角。红框标出了 Go2 在三个画面中的位置。

## Isaac Sim 6.2 仿真演示

[![Go2 转向绕过蓝色障碍物，RViz 同步显示逐步扩展的激光地图](./asset/go2-navigation.gif)](./asset/go2-navigation.mp4)

左侧是 Go2 在 Isaac Sim 中转向绕过蓝色障碍物的过程。右侧 RViz 实时显示 SLAM Toolbox 生成的地图，绿线表示 Nav2 规划路径，蓝线表示里程计记录的实际轨迹。

3 倍速预览 · [原速视频](./asset/go2-navigation.mp4) · [单机位行走](./asset/go2-walk.mp4) · [绕障截图](./asset/go2-detour.png) · [SLAM 地图](./asset/go2-map.png)

本工具箱使用 ROS 2、SLAM Toolbox 和 Nav2 为 Unitree Go2 EDU 建图和导航。Foxy 实机分支还支持激光点云累积和 GStreamer 相机推流。

## 选择运行环境

| 分支 | Ubuntu | ROS 2 | Go2 EDU 实机 | Isaac Sim | Isaac Lab | 仿真端 Python |
| --- | --- | --- | --- | --- | --- | --- |
| [foxy](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/foxy) | 20.04 | Foxy | [已测试 · 实机指南](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/foxy/asset/real_world_zh.md) | — | — | — |
| [humble](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/humble) | 22.04 | Humble | 未测试 | [5.1.0 · 仿真指南](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation_zh.md) | v2.3.2 | 3.11 |
| [main](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/main) | 24.04 | Jazzy | 未测试 | [6.2.0 · 仿真指南](./asset/simulation_zh.md) | v3.0.0 | 3.12 |

实机测试仅覆盖 Go2 EDU 扩展坞自带计算机，固件版本为 v1.1.7。网线直连外部 PC 的方式未测试。

## `main` · 启动 Isaac Sim 6.2 与 ROS 2 Jazzy

[仿真程序](./simulation/run.py)运行一台配有 RTX 激光雷达和可选前置 RGB 相机的 Go2。请为不同仿真版本分别创建 Python 环境和 ROS 2 工作空间。

```bash
git clone --branch main https://github.com/andy-zhuo-02/go2_ros2_toolbox.git go2-main
cd go2-main
```

按 [Isaac Sim 6.2 指南](./asset/simulation_zh.md)安装依赖并激活仿真环境。在仓库根目录运行以下测试，通过后再启动导航。

```bash
bash simulation/run.sh --headless --smoke-test
```

按 **W/S** 前进或后退，按 **Z/C** 左转或右转。Nav2 使用 MPPI 的 `DiffDrive` 运动模型，仿真桥会忽略横移指令（`linear.y`）。

## 贡献与维护

Foxy 实机修复请提交到 `foxy`，Humble 和 Isaac Sim 5.1 的兼容性修复请提交到 `humble`，Jazzy 上的新功能请提交到 `main`。公共修复按需移植到相关分支，并在各分支分别验证。

如果觉得本项目有用，请点个 Star ⭐️ 支持一下！

## 📄 许可证

本项目采用 MIT 许可证，详见 [LICENSE](LICENSE) 文件。

## 🙏 鸣谢

- Unitree Robotics 提供 Go2 EDU 平台
- ROS2 社区的导航与 SLAM 工具
- 本工具箱的贡献者与用户

## 📞 支持

如遇问题或有疑问，请：

1. 查看 [Issues](https://github.com/andy-zhuo-02/go2_ros2_toolbox/issues) 页面
2. 创建新 issue 并详细描述问题
3. 附上系统信息与错误日志

---

**注意**：本工具箱为非官方项目，与 Unitree Robotics 无直接关联。
