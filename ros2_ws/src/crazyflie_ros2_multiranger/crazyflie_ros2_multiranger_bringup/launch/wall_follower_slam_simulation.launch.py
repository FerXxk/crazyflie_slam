import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # Setup project paths
    pkg_project_crazyflie_gazebo = get_package_share_directory('ros_gz_crazyflie_bringup')

    # Launch Crazyflie Gazebo simulation
    crazyflie_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_project_crazyflie_gazebo, 'launch', 'crazyflie_simulation.launch.py'))
    )

    # Wall following node (simulación)
    # wall_following = Node(
    #     package='crazyflie_ros2_multiranger_wall_following',
    #     executable='wall_following_multiranger',
    #     name='wall_following',
    #     output='screen',
    #     parameters=[
    #         {'robot_prefix': 'crazyflie'},
    #         {'use_sim_time': True},
    #         {'delay': 5.0},
    #         {'max_turn_rate': 0.7},
    #         {'max_forward_speed': 0.5},
    #         {'wall_following_direction': 'right'}
    #     ]
    # )

    # SLAM Toolbox node
    slam_params = os.path.join(
        get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async.yaml')
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {"use_sim_time": True, "queue_size": 20,}],
        remappings=[
            ('scan', 'crazyflie/scan')
        ]
    )

    rviz_config_path = os.path.join(
        get_package_share_directory('crazyflie_ros2_multiranger_bringup'),
        'config',
        'sim_mapping.rviz')

    rviz = Node(
        package='rviz2',
        namespace='',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}]
    )

    basefootprint_projector = Node(
        package='crazyflie_ros2_multiranger_wall_following',
        executable='basefootprint_projector',
        name='basefootprint_projector',
        output='screen',
        parameters=[{'use_sim_time': True, 'base_frame': 'crazyflie/base_ground'}]
    )

    # baseground_to_multiranger_tf = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_tf_pub_baseground_multiranger',
    #     arguments=['0', '0', '0', '0', '0', '0',
    #             'crazyflie/base_ground',
    #             'crazyflie/crazyflie/body/multiranger',
    #             '--ros-args', '-p', 'use_sim_time:=true'],
    #     output='screen'
    # )

    multiranger_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_multiranger',
        arguments=[
            '0', '0', '0',     # x y z (ajusta la altura real)
            '0', '0', '0',       # roll pitch yaw
            'crazyflie/base_ground',
            'crazyflie/crazyflie/body/multiranger'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )


    return LaunchDescription([
        crazyflie_simulation,
        #wall_following,
        slam_toolbox,
        basefootprint_projector,
        # baseground_to_multiranger_tf,
        multiranger_tf,
        rviz
    ])