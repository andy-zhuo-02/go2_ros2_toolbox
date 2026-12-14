from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Humble Nav2 uses cmd_vel_nav internally. Forward only the final Twist.
    # The simulator owns odometry, TF and cameras. Never start the sport client here.
    return LaunchDescription([
        Node(
            package='topic_tools',
            executable='relay',
            name='go2_sim_cmd_vel_relay',
            arguments=['/cmd_vel', '/unitree_go2/cmd_vel'],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
    ])
