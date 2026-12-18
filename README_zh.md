# Go2 ROS2 Toolbox（中文说明）

[English](./README.md)

[![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-6.2.0-76b900.svg)](./asset/simulation_zh.md)
[![仿真 ROS 2](https://img.shields.io/badge/Simulation-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![实机 ROS 2](https://img.shields.io/badge/Hardware-Foxy-green.svg)](./asset/real_world_zh.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

使用 ROS 2 为 Unitree Go2 EDU 建图和导航。你可以先在 Isaac Sim 中验证路线，也可以按[实机指南](./asset/real_world_zh.md)部署到机器人。

如果觉得本项目有用，请点个 Star ⭐️ 支持一下！

[![Go2 转向绕过蓝色障碍物，RViz 同步显示逐步扩展的激光地图](./asset/go2-navigation.gif)](./asset/go2-navigation.mp4)

左侧是 Go2 在 Isaac Sim 中转向绕过蓝色障碍物的过程。右侧 RViz 实时显示 SLAM Toolbox 生成的地图，绿线表示 Nav2 规划路径，蓝线表示里程计记录的实际轨迹。

3 倍速预览 · [原速视频](./asset/go2-navigation.mp4) · [单机位行走](./asset/go2-walk.mp4) · [绕障截图](./asset/go2-detour.png) · [SLAM 地图](./asset/go2-map.png) · [早期演示](./asset/demo.gif)

## 🚀 功能特性

- **激光雷达集成**：实时点云处理与累积
- **相机支持**：基于 GStreamer 的相机采集与推流
- **SLAM 能力**：集成 SLAM Toolbox 进行建图
- **导航系统**：完整集成 Navigation2 实现自主导航
- **ROS 2 支持**：仿真端使用 Jazzy，原有实机环境保留 Foxy

## 🖥️ 仿真环境（Simulation）

[仓库内的仿真程序](./simulation/run.py) 面向 Ubuntu 24.04，使用 **Isaac Sim 6.2.0、Isaac Lab v3.0.0 和 Python 3.12**。默认运行一台 Go2，搭载 RTX 激光雷达和可选 RGB 相机。ROS 2 Jazzy 在独立终端运行 SLAM Toolbox 和 Nav2。

按 **W/S** 前进或后退，按 **Z/C** 左转或右转。仿真导航使用 MPPI 的 `DiffDrive` 运动模型，ROS 桥会忽略横移指令（`linear.y`）。

请按[中文安装和验证指南](./asset/simulation_zh.md)准备环境。安装好后，在本仓库根目录执行 `bash simulation/run.sh --headless --smoke-test`，先验证仿真，再启动导航。

## 🤖 实机环境（Real World）

[实机部署与使用指南](./asset/real_world_zh.md)涵盖安装、运行和开发步骤。以下为已测试的实机环境。

- **操作系统**：Ubuntu 20.04
- **ROS2**：Foxy
- **固件**：v1.1.7（已测试）

## 🤝 贡献

欢迎贡献代码！请随时提交 issue 或 pull request。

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
