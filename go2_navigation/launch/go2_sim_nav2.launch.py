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
            # Turn to follow the path. The simulator ignores lateral commands.
            'controller_server.ros__parameters.FollowPath.motion_model': 'DiffDrive',
            'controller_server.ros__parameters.FollowPath.vy_max': '0.0',
            'controller_server.ros__parameters.FollowPath.vx_max': '0.4',
            'controller_server.ros__parameters.FollowPath.wz_max': '1.0',
            'controller_server.ros__parameters.FollowPath.time_steps': '32',
            'controller_server.ros__parameters.FollowPath.vx_std': '0.3',
            'controller_server.ros__parameters.FollowPath.PathFollowCritic.cost_weight': '16.0',
            'controller_server.ros__parameters.FollowPath.GoalCritic.cost_weight': '18.0',
            # Position first. With no strafing, facing the final heading too
            # early can leave the target directly beside the robot.
            'controller_server.ros__parameters.FollowPath.GoalAngleCritic.threshold_to_consider': '0.26',
            'controller_server.ros__parameters.FollowPath.GoalAngleCritic.cost_weight': '5.0',
            'controller_server.ros__parameters.progress_checker.required_movement_radius': '0.15',
            'controller_server.ros__parameters.general_goal_checker.stateful': 'false',
            'controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance': '0.20',
            'controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance': '0.12',
            'planner_server.ros__parameters.GridBased.tolerance': '0.10',
            'robot_radius': '0.35',
            'inflation_radius': '0.85',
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
