# Go2 ROS2 Toolbox

[中文](./README_zh.md)

[![Hardware · Foxy](https://img.shields.io/badge/Hardware-Foxy-green.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/foxy/asset/real_world.md)
[![Isaac Sim 5.1.0 · ROS 2 Humble](https://img.shields.io/badge/Isaac%20Sim%205.1.0-ROS%202%20Humble-3572a5.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation.md)
[![Isaac Sim 6.2.0 · ROS 2 Jazzy](https://img.shields.io/badge/Isaac%20Sim%206.2.0-ROS%202%20Jazzy-76b900.svg)](./asset/simulation.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

## Go2 EDU hardware demo · ROS 2 Foxy

![Go2 navigating a physical obstacle course with an overhead view, RViz map and station camera](./asset/demo.gif)

The overhead view on the left shows how barriers, columns and boxes form the course. The red boxes mark Go2 in that view, on the RViz map (top right) and in the station camera feed (bottom right).

## Isaac Sim 6.2 demo

[![Go2 turns around a blue obstacle as the lidar map expands in RViz](./asset/go2-navigation.gif)](./asset/go2-navigation.mp4)

Go2 walks around the blue obstacle in Isaac Sim (left) while SLAM Toolbox builds the map in RViz (right). The green line shows the Nav2 plan and the blue line traces the recorded odometry.

3× preview · [Original speed](./asset/go2-navigation.mp4) · [Go2 walking](./asset/go2-walk.mp4) · [Detour screenshot](./asset/go2-detour.png) · [SLAM map](./asset/go2-map.png)

Map and navigate with a Unitree Go2 EDU using ROS 2, SLAM Toolbox and Nav2. The Foxy hardware branch also provides lidar point cloud accumulation and GStreamer camera streaming.

## Choose your environment

| Branch | Ubuntu | ROS 2 | Go2 EDU hardware | Isaac Sim | Isaac Lab | Simulator Python |
| --- | --- | --- | --- | --- | --- | --- |
| [foxy](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/foxy) | 20.04 | Foxy | [Tested · Setup guide](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/foxy/asset/real_world.md) | — | — | — |
| [humble](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/humble) | 22.04 | Humble | Untested | [5.1.0 · Setup guide](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation.md) | v2.3.2 | 3.11 |
| [main](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/main) | 24.04 | Jazzy | Untested | [6.2.0 · Setup guide](./asset/simulation.md) | v3.0.0 | 3.12 |

Hardware testing covered the Go2 EDU onboard expansion dock computer with firmware v1.1.7. An external PC connected by Ethernet remains untested.

## `main` · Run Isaac Sim 6.2 with ROS 2 Jazzy

The [simulator](./simulation/run.py) runs one Go2 with RTX lidar and an optional front RGB camera. Use a separate Python environment and ROS 2 workspace for each simulator version.

```bash
git clone --branch main https://github.com/andy-zhuo-02/go2_ros2_toolbox.git go2-main
cd go2-main
```

Follow the [Isaac Sim 6.2 guide](./asset/simulation.md) to install dependencies and activate the simulator environment. Run this smoke test from the repository root before starting navigation.

```bash
bash simulation/run.sh --headless --smoke-test
```

Use **W/S** to walk forward or backward and **Z/C** to turn. Nav2 uses the MPPI `DiffDrive` model. The simulation bridge ignores lateral commands (`linear.y`).

## Contributing

Target `foxy` for Foxy hardware fixes, `humble` for Humble and Isaac Sim 5.1 compatibility, and `main` for new development on Jazzy. Port shared fixes selectively and test each affected branch.

If you find this project helpful, please give it a Star ⭐️ to support us!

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
