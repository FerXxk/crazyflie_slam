from setuptools import find_packages, setup

package_name = 'crazyflie_ros2_multiranger_wall_following'
submodule_name = 'crazyflie_ros2_multiranger_wall_following/wall_following'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, submodule_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/' + f for f in __import__('os').listdir('launch') if f.endswith('.launch.py')]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kimberly McGuire',
    maintainer_email='kimberly@bitcraze.io',
    description='Wall following for Crazyflie using multiranger data',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wall_following_multiranger = crazyflie_ros2_multiranger_wall_following.wall_following_multiranger:main',
            'basefootprint_projector = crazyflie_ros2_multiranger_wall_following.basefootprint_projector:main',
            'navigation = crazyflie_ros2_multiranger_wall_following.navigation:main',
            'set_initial_pose = crazyflie_ros2_multiranger_wall_following.set_initial_pose:main',
            'slam = crazyflie_ros2_multiranger_wall_following.slam:main'
        ],
    },
)
