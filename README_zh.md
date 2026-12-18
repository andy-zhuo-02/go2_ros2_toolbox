# Go2 ROS2 Toolbox（中文说明）

[English](./README.md)

[![Isaac Sim 6.2.0 · ROS 2 Jazzy](https://img.shields.io/badge/Isaac%20Sim%206.2.0-ROS%202%20Jazzy-76b900.svg)](./asset/simulation_zh.md)
[![Isaac Sim 5.1.0 · ROS 2 Humble](https://img.shields.io/badge/Isaac%20Sim%205.1.0-ROS%202%20Humble-3572a5.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/77c144d9ce7a6dffc33a17ca3f74706c6140ad97/asset/simulation_zh.md)
[![实机 ROS 2](https://img.shields.io/badge/Hardware-Foxy-green.svg)](./asset/real_world_zh.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

使用 ROS 2 为 Unitree Go2 EDU 建图和导航。你可以先在 Isaac Sim 中验证路线，也可以按[实机指南](./asset/real_world_zh.md)部署到机器人。

如果觉得本项目有用，请点个 Star ⭐️ 支持一下！

## 实机场景搭建与导航

![Go2 在实地障碍场中行走，画面同时展示场地俯视图、RViz 和工作站视角](./asset/demo.gif)

左侧俯视图展示了场地中围挡、立柱和箱体的布局。右上角是 RViz 地图，右下角是工作站视角。红框标出了 Go2 在三个画面中的位置。

## Isaac Sim 6.2 仿真演示

[![Go2 转向绕过蓝色障碍物，RViz 同步显示逐步扩展的激光地图](./asset/go2-navigation.gif)](./asset/go2-navigation.mp4)

左侧是 Go2 在 Isaac Sim 中转向绕过蓝色障碍物的过程。右侧 RViz 实时显示 SLAM Toolbox 生成的地图，绿线表示 Nav2 规划路径，蓝线表示里程计记录的实际轨迹。

3 倍速预览 · [原速视频](./asset/go2-navigation.mp4) · [单机位行走](./asset/go2-walk.mp4) · [绕障截图](./asset/go2-detour.png) · [SLAM 地图](./asset/go2-map.png)

## 🚀 功能特性

- **激光雷达集成**：实时点云处理与累积
- **相机支持**：基于 GStreamer 的相机采集与推流
- **SLAM 能力**：集成 SLAM Toolbox 进行建图
- **导航系统**：完整集成 Navigation2 实现自主导航
- **ROS 2 支持**：仿真使用 Jazzy 或 Humble，实机使用 Foxy。

## 🖥️ 仿真版本与安装

| Isaac Sim | Ubuntu | Isaac Lab | 仿真端 Python | ROS 2 | 代码与指南 |
| --- | --- | --- | --- | --- | --- |
| **6.2.0**（默认） | 24.04 | v3.0.0 | 3.12 | Jazzy | [main](./simulation/run.py) · [6.2 安装指南](./asset/simulation_zh.md) |
| **5.1.0**（历史版本） | 22.04 | v2.3.2 | 3.11 | Humble | [77c144d](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/77c144d9ce7a6dffc33a17ca3f74706c6140ad97) · [5.1 安装指南](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/77c144d9ce7a6dffc33a17ca3f74706c6140ad97/asset/simulation_zh.md) |

两版均可运行单台 Go2，使用 RTX 激光雷达、可选前置 RGB 相机、SLAM Toolbox 和 Nav2。请为两版分别创建 Python 环境和 ROS 2 工作空间。

**Isaac Sim 6.2** 使用当前 `main` 分支。按 **W/S** 前进或后退，按 **Z/C** 左转或右转。Nav2 使用 MPPI 的 `DiffDrive` 运动模型，仿真 ROS 桥会忽略横移指令（`linear.y`）。

**Isaac Sim 5.1** 使用固定提交 `77c144d`。在完整克隆的仓库根目录执行以下命令，即可在独立目录中按 5.1 指南安装，当前工作目录的文件会保持不变。

```bash
git worktree add --detach ../go2-isaac51 77c144d9ce7a6dffc33a17ca3f74706c6140ad97
cd ../go2-isaac51
```

按对应指南完成安装并激活仿真环境后，在所选版本的仓库根目录执行 `bash simulation/run.sh --headless --smoke-test`，验证通过后再启动导航。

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
