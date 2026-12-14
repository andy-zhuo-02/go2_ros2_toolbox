# Go2 ROS2 Toolbox

[![ROS2](https://img.shields.io/badge/ROS2-Foxy-green.svg)](https://docs.ros.org/en/foxy/)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Ubuntu%2020.04-orange.svg)](https://ubuntu.com/)

[🇨🇳 中文版 README](./README_zh.md)

A comprehensive ROS2 toolbox for Unitree Go2 EDU robot, providing SLAM and navigation capabilities for autonomous operation.

If you find this project helpful, please give it a Star ⭐️ to support us!

<div align="center">
  <img src="asset/demo.gif" alt="Go2 ROS2 Toolbox Demo" width="100%" style="background-color: #1a1a1a;">
</div>

## 🚀 Features

- **LiDAR Integration**: Real-time point cloud processing and accumulation
- **Camera Support**: GStreamer-based camera capture and streaming
- **SLAM Capabilities**: Integration with SLAM Toolbox for mapping
- **Navigation Stack**: Full Navigation2 integration for autonomous navigation
- **ROS2 Native**: Built specifically for ROS2 Foxy ecosystem

## 🖥️Simulation

The [in-repo simulator](./simulation/run.py) targets **Isaac Sim 5.1.0, Isaac Lab v2.3.2 and Python 3.11** on Ubuntu 22.04. It runs one Go2 with RTX lidar and optional RGB. ROS 2 Humble runs SLAM Toolbox and Nav2 in a separate shell.

Follow the [installation and validation guide](./asset/simulation.md). After setup, run `bash simulation/run.sh --headless --smoke-test` from this checkout before launching navigation.

## 🤖Real World

The instruction for the real world installation is in [Real World](./asset/real_world.md).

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
