from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    wall_following_launch = os.path.join(
        get_package_share_directory('crazyflie_ros2_multiranger_bringup'), 'launch', 'wall_follower_mapper_simulation.launch.py')
    slam_params = os.path.join(
        get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async.yaml')

    return LaunchDescription([
        # Launch wall following + mapping + simulation (ya funcional)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(wall_following_launch)
        ),
        # Launch SLAM Toolbox
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params],
            remappings=[
                ('scan', '/scan'),
                ('odom', '/odom'),
                ('tf', 'tf'),
                ('tf_static', 'tf_static')
            ]
        )
    ])
