import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # Paths a paquetes y configs
    pkg_crazyswarm2 = get_package_share_directory('crazyflie')
    pkg_multiranger_bringup = get_package_share_directory('crazyflie_ros2_multiranger_bringup')

    crazyflies_yaml = os.path.join(
        pkg_multiranger_bringup,
        'config',
        'crazyflie_real_crazyswarm2.yaml'
    )

    rviz_config = os.path.join(
        pkg_multiranger_bringup,
        'config',
        'real_mapping.rviz'
    )

    # 0. Nodo para inicializar la pose de AMCL automáticamente
    set_initial_pose = Node(
        package='crazyflie_ros2_multiranger_wall_following',
        executable='set_initial_pose',
        name='set_initial_pose',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    # 1. Lanzar Crazyflie real (Crazyswarm2 backend)
    # MODIFICACIÓN: Se añade 'gui': 'False' para evitar errores de librerías
    crazyflie_real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_crazyswarm2, 'launch', 'launch.py')
        ),
        launch_arguments={
            'crazyflies_yaml_file': crazyflies_yaml,
            'backend': 'cflib',
            'mocap': 'False',
            'rviz': 'False',
            'gui': 'False'  # <--- CORRECCIÓN CRÍTICA DE ESTABILIDAD
        }.items()
    )

    # 2. Velocidad multiplexer
    crazyflie_vel_mux = Node(
        package='crazyflie',
        executable='vel_mux.py',
        name='vel_mux',
        output='screen',
        parameters=[
            {'hover_height': 0.3},
            {'incoming_twist_topic': '/cmd_vel'},
            {'robot_prefix': 'crazyflie_real'}
        ]
    )


    # 3. Nodo SLAM de partículas (slam.py)
    slam_node = Node(
        package='crazyflie_ros2_multiranger_wall_following',
        executable='slam',
        name='slam',
        output='screen',
        parameters=[
            {'robot_prefix': 'crazyflie_real'},
            {'use_sim_time': False}
        ]
    )

    # 3.1. Nodo de navegación autónoma (navigation.py)
    # navigation_node = Node(
    #     package='crazyflie_ros2_multiranger_wall_following',
    #     executable='navigation',
    #     name='autonomous_navigation',
    #     output='screen',
    #     parameters=[
    #         {'robot_prefix': 'crazyflie_real'},
    #         {'use_sim_time': False}
    #     ]
    # )


    # # 4. Nodo de localización AMCL
    # amcl_node = Node(
    #     package='nav2_amcl',
    #     executable='amcl',
    #     name='amcl',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': False,
    #         'base_frame_id': 'crazyflie_real/base_link',
    #         'odom_frame_id': 'crazyflie_real/odom',
    #         'scan_topic': '/crazyflie_real/scan',
    #         'map_topic': '/crazyflie_real/map',
    #         'use_map_topic': True,
    #         'min_particles': 300,
    #         'max_particles': 1000,
    #         'kld_err': 0.05,
    #         'kld_z': 0.99,
    #         'update_min_d': 0.05,
    #         'update_min_a': 0.05,
    #         'resample_interval': 1,
    #         'alpha_slow': 0.001,
    #         'alpha_fast': 0.1
    #     }]
    # )

    # 5. LIFECYCLE MANAGER (NUEVO)
    # Necesario para que AMCL se active y empiece a funcionar
    # lifecycle_manager = Node(
    #     package='nav2_lifecycle_manager',
    #     executable='lifecycle_manager',
    #     name='lifecycle_manager_localization',
    #     output='screen',
    #     parameters=[
    #         {'use_sim_time': False},
    #         {'autostart': True},
    #         {'node_names': ['amcl']}
    #     ]
    # )

    # 6. PUENTES DE TF (NUEVO)
    # Soluciona el error: "No transform from [crazyflie_real/base_link] to [map]"
    
    # Puente A: Conecta la odometría con el mundo
    tf_bridge_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'crazyflie_real/odom', 'world'],
        parameters=[{'use_sim_time': False}]
    )

    # Puente B: Conecta el robot del driver con el robot de navegación
    tf_bridge_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_base',
        arguments=['0', '0', '0', '0', '0', '0', 'crazyflie_real', 'crazyflie_real/base_link'],
        parameters=[{'use_sim_time': False}]
    )

    # 7. TF del Sensor Multiranger
    multiranger_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_multiranger',
        arguments=[
            '0', '0', '0.03',
            '0', '0', '0',
            'crazyflie_real/base_link',
            'crazyflie_real/crazyflie/body/multiranger'
        ],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )

    # 8. RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}]
    )

    # LaunchDescription final con TODOS los nodos
    return LaunchDescription([
        crazyflie_real,
        tf_bridge_odom,     # <-- Agregado
        tf_bridge_base,     # <-- Agregado
        slam_node,
        # simple_mapper,
        # amcl_node,
        # lifecycle_manager,  # <-- Agregado
        crazyflie_vel_mux,
        multiranger_tf,
        rviz,
        set_initial_pose,
        # navigation_node     # <-- Agregado
    ])