import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include_launch(package, filename):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('go2_core'), 'config', 'sim_default.rviz'
    )
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        include_launch('go2_core', 'go2_sim_base.launch.py'),
        include_launch('go2_perception', 'go2_sim_pointcloud_process.launch.py'),
        include_launch('go2_slam', 'go2_sim_slamtoolbox.launch.py'),
        include_launch('go2_navigation', 'go2_sim_nav2.launch.py'),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
