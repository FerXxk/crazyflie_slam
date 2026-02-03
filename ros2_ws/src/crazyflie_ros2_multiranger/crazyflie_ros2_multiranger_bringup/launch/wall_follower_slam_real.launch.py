import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Setup project paths
    pkg_project_crazyswarm2 = get_package_share_directory('crazyflie')
    pkg_multiranger_bringup = get_package_share_directory('crazyflie_ros2_multiranger_bringup')
    crazyflies_yaml = os.path.join(
        pkg_multiranger_bringup,
        'config',
        'crazyflie_real_crazyswarm2.yaml')

    # Start up a crazyflie server through the Crazyswarm2 project
    crazyflie_real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_project_crazyswarm2, 'launch'), '/launch.py']),
        launch_arguments={'crazyflies_yaml_file': crazyflies_yaml, 'backend': 'cflib', 'mocap': 'False', 'rviz': 'False'}.items()
    )

    # # Wall following node (real)
    # wall_following = Node(
    #     package='crazyflie_ros2_multiranger_wall_following',
    #     executable='wall_following_multiranger',
    #     name='wall_following',
    #     output='screen',
    #     parameters=[
    #         {'robot_prefix': 'crazyflie_real'},
    #         {'use_sim_time': False},
    #         {'delay': 5.0},
    #         {'max_turn_rate': 0.7},
    #         {'max_forward_speed': 0.5},
    #         {'wall_following_direction': 'right'}
    #     ]
    # )

    # SLAM Toolbox node (real)
    slam_params = os.path.join(
        get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async.yaml')
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {"use_sim_time": False, "queue_size": 20, "base_frame": "crazyflie_real/base_ground"}],
        remappings=[
            ('scan', 'crazyflie_real/scan')
        ]
    )

    rviz_config_path = os.path.join(
        get_package_share_directory('crazyflie_ros2_multiranger_bringup'),
        'config',
        'real_mapping.rviz')

    rviz = Node(
        package='rviz2',
        namespace='',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': False}]
    )

    basefootprint_projector = Node(
        package='crazyflie_ros2_multiranger_wall_following',
        executable='basefootprint_projector',
        name='basefootprint_projector',
        output='screen',
        parameters=[{'use_sim_time': False, 'base_frame': 'crazyflie_real/base_ground', 'odom_frame': 'crazyflie_real/odom'}]
    )


    multiranger_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_multiranger',
        arguments=[
            '0', '0', '0',     # x y z (ajusta la altura real)
            '0', '0', '0',     # roll pitch yaw
            'crazyflie_real/base_ground',
            'crazyflie_real/crazyflie_real/body/multiranger'
        ],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )

    odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_odom',
        arguments=[
            '0', '0', '0',      # x y z
            '0', '0', '0',      # roll pitch yaw
            'world',
            'crazyflie_real/odom'
        ],
        output='screen',
        parameters=[{'use_sim_time': False}]
    )


    return LaunchDescription([
        crazyflie_real,
        # wall_following,
        slam_toolbox,
        basefootprint_projector,
        multiranger_tf,
        odom_tf,
        rviz
    ])
