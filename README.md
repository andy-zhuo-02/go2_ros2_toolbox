# Go2 ROS2 Toolbox

[![Isaac Sim 6.2.0 · ROS 2 Jazzy](https://img.shields.io/badge/Isaac%20Sim%206.2.0-ROS%202%20Jazzy-76b900.svg)](./asset/simulation.md)
[![Isaac Sim 5.1.0 · ROS 2 Humble](https://img.shields.io/badge/Isaac%20Sim%205.1.0-ROS%202%20Humble-3572a5.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/77c144d9ce7a6dffc33a17ca3f74706c6140ad97/asset/simulation.md)
[![Hardware ROS 2](https://img.shields.io/badge/Hardware-Foxy-green.svg)](./asset/real_world.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

[🇨🇳 中文版 README](./README_zh.md)

Map and navigate with the Unitree Go2 EDU using ROS 2. Test a route in Isaac Sim or follow the [hardware guide](./asset/real_world.md) to run on the robot.

If you find this project helpful, please give it a Star ⭐️ to support us!

## Real-world test course and navigation

![Go2 navigating a physical obstacle course with an overhead view, RViz map and station camera](./asset/demo.gif)

The overhead view on the left shows how barriers, columns and boxes form the course. The red boxes mark Go2 in that view, on the RViz map (top right) and in the station camera feed (bottom right).

## Isaac Sim 6.2 demo

[![Go2 turns around a blue obstacle as the lidar map expands in RViz](./asset/go2-navigation.gif)](./asset/go2-navigation.mp4)

Go2 walks around the blue obstacle in Isaac Sim (left) while SLAM Toolbox builds the map in RViz (right). The green line shows the Nav2 plan and the blue line traces the recorded odometry.

3× preview · [Original speed](./asset/go2-navigation.mp4) · [Go2 walking](./asset/go2-walk.mp4) · [Detour screenshot](./asset/go2-detour.png) · [SLAM map](./asset/go2-map.png)

## 🚀 Features

- **LiDAR Integration**: Real-time point cloud processing and accumulation
- **Camera Support**: GStreamer-based camera capture and streaming
- **SLAM Capabilities**: Integration with SLAM Toolbox for mapping
- **Navigation Stack**: Full Navigation2 integration for autonomous navigation
- **ROS 2**: Jazzy or Humble for simulation and Foxy for hardware.

## 🖥️ Simulation versions and setup

| Isaac Sim | Ubuntu | Isaac Lab | Simulator Python | ROS 2 | Code and setup |
| --- | --- | --- | --- | --- | --- |
| **6.2.0** (default) | 24.04 | v3.0.0 | 3.12 | Jazzy | [main](./simulation/run.py) · [6.2 guide](./asset/simulation.md) |
| **5.1.0** (legacy) | 22.04 | v2.3.2 | 3.11 | Humble | [77c144d](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/77c144d9ce7a6dffc33a17ca3f74706c6140ad97) · [5.1 guide](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/77c144d9ce7a6dffc33a17ca3f74706c6140ad97/asset/simulation.md) |

Both versions run one Go2 with RTX lidar, an optional front RGB camera, SLAM Toolbox and Nav2. Use a separate Python environment and ROS 2 workspace for each version.

**Isaac Sim 6.2** runs on `main`. Use **W/S** to walk forward or backward and **Z/C** to turn. Nav2 uses the MPPI `DiffDrive` model. The simulation bridge ignores lateral velocity commands (`linear.y`).

**Isaac Sim 5.1** uses commit `77c144d`. From the root of a full clone, create a separate checkout for the 5.1 guide while leaving your current files in place.

```bash
git worktree add --detach ../go2-isaac51 77c144d9ce7a6dffc33a17ca3f74706c6140ad97
cd ../go2-isaac51
```

After following the matching guide and activating the simulator environment, run `bash simulation/run.sh --headless --smoke-test` from the selected checkout before starting navigation.

## 🤖 Real World

Follow the [hardware guide](./asset/real_world.md) for installation and operation. The following configuration was tested on the robot.

- **OS**: Ubuntu 20.04
- **ROS2**: Foxy
- **Firmware**: v1.1.7

## 🤝 Contributing

We welcome contributions! Please feel free to submit issues and pull requests.

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 🙏 Acknowledgments

- Unitree Robotics for the Go2 EDU platform
- ROS2 community for the excellent navigation and SLAM tools
- Contributors and users of this toolbox

## 📞 Support

If you encounter any issues or have questions, please:

1. Check the [Issues](https://github.com/andy-zhuo-02/go2_ros2_toolbox/issues) page
2. Create a new issue with detailed information
3. Include system information and error logs

---

**Note**: This is an unofficial toolbox and is not affiliated with Unitree Robotics.
