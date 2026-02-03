import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    wall_following = Node(
        package='crazyflie_ros2_multiranger_wall_following',
        executable='wall_following_multiranger',
        name='wall_following',
        output='screen',
        parameters=[
            {'robot_prefix': 'crazyflie'},
            {'use_sim_time': True},
            {'delay': 5.0},
            {'max_turn_rate': 0.7},
            {'max_forward_speed': 0.2},
            {'wall_following_direction': 'right'}
        ]
    )

    return LaunchDescription([
        wall_following
    ])
