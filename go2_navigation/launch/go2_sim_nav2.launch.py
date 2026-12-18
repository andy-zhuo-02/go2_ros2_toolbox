import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('go2_navigation'), 'config', 'nav2_sim_params.yaml'
    )
    navigation_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py'
    )
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch),
            launch_arguments={
                'params_file': params_file,
                'use_sim_time': 'true',
            }.items(),
        )
    ])
