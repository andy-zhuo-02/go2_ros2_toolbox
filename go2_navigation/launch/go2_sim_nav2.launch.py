import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Keep MPPI, behavior plugins and lifecycle nodes in sync with Jazzy Nav2.
    bringup = get_package_share_directory('nav2_bringup')
    params_file = RewrittenYaml(
        source_file=os.path.join(bringup, 'params', 'nav2_params.yaml'),
        param_rewrites={
            'base_frame_id': 'base_link',
            'odom_topic': '/unitree_go2/odom',
            'controller_server.ros__parameters.odom_topic': '/unitree_go2/odom',
            'controller_server.ros__parameters.FollowPath.visualize': 'false',
            # Preserve cmd_vel_nav -> cmd_vel_smoothed -> collision_monitor.
            'collision_monitor.ros__parameters.cmd_vel_out_topic': '/unitree_go2/cmd_vel',
        },
        convert_types=True,
    )
    navigation_launch = os.path.join(bringup, 'launch', 'navigation_launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch),
            launch_arguments={
                'params_file': params_file,
                'use_sim_time': 'true',
            }.items(),
        )
    ])
