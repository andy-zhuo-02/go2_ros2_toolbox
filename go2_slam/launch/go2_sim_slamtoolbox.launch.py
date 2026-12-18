import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('go2_slam'), 'config', 'mapper_params_sim_online_async.yaml'
    )
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py'
    )
    # SLAM reads odom -> base_scan from TF and publishes map -> odom.
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': params_file,
                'use_sim_time': 'true',
            }.items(),
        )
    ])
