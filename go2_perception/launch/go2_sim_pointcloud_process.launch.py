from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Preserve Isaac's acquisition timestamp through the upstream converter.
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_node',
            remappings=[
                ('cloud_in', '/unitree_go2/lidar/point_cloud'),
                ('scan', '/scan'),
            ],
            parameters=[{
                'use_sim_time': True,
                'target_frame': 'base_scan',
                'transform_tolerance': 0.01,
                'min_height': -0.1,
                'max_height': 1.0,
                'angle_min': -3.14,
                'angle_max': 3.14,
                'angle_increment': 0.0087,
                'scan_time': 0.1,  # 10 Hz lidar
                'range_min': 0.10,
                'range_max': 20.0,
                'use_inf': True,
            }],
        )
    ])
