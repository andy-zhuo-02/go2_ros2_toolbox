# Go2 ROS2 Toolbox

[中文](./README_zh.md)

[![Hardware · Foxy](https://img.shields.io/badge/Hardware-Foxy-green.svg)](./asset/real_world.md)
[![Isaac Sim 5.1.0 · ROS 2 Humble](https://img.shields.io/badge/Isaac%20Sim%205.1.0-ROS%202%20Humble-3572a5.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation.md)
[![Isaac Sim 6.2.0 · ROS 2 Jazzy](https://img.shields.io/badge/Isaac%20Sim%206.2.0-ROS%202%20Jazzy-76b900.svg)](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/main/asset/simulation.md)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

## Go2 EDU hardware demo · ROS 2 Foxy

![Go2 navigating a physical obstacle course with an overhead view, RViz map and station camera](./asset/demo.gif)

The overhead view on the left shows how barriers, columns and boxes form the course. The red boxes mark Go2 in that view, on the RViz map (top right) and in the station camera feed (bottom right).

Map and navigate with a Unitree Go2 EDU using ROS 2, SLAM Toolbox and Nav2. The Foxy hardware branch also provides lidar point cloud accumulation and GStreamer camera streaming.

## Choose your environment

| Branch | Ubuntu | ROS 2 | Go2 EDU hardware | Isaac Sim | Isaac Lab | Simulator Python |
| --- | --- | --- | --- | --- | --- | --- |
| [foxy](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/foxy) | 20.04 | Foxy | [Tested · Setup guide](./asset/real_world.md) | — | — | — |
| [humble](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/humble) | 22.04 | Humble | Untested | [5.1.0 · Setup guide](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/humble/asset/simulation.md) | v2.3.2 | 3.11 |
| [main](https://github.com/andy-zhuo-02/go2_ros2_toolbox/tree/main) | 24.04 | Jazzy | Untested | [6.2.0 · Setup guide](https://github.com/andy-zhuo-02/go2_ros2_toolbox/blob/main/asset/simulation.md) | v3.0.0 | 3.12 |

Hardware testing covered the Go2 EDU onboard expansion dock computer with firmware v1.1.7. An external PC connected by Ethernet remains untested.

## `foxy` · Run on the robot

Follow the [Foxy hardware guide](./asset/real_world.md) to install the Unitree packages, clone the `foxy` branch into your ROS 2 workspace and build it. This branch maintains the robot drivers, lidar processing, camera streaming, mapping and navigation.

After building, run these commands on the onboard computer.

```bash
cd ~/go2_ros2_ws
source install/setup.bash
ros2 launch go2_core go2_startup.launch.py
```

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
