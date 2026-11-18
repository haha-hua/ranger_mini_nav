import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')

    use_rviz = LaunchConfiguration('use_rviz', default='true')
    start_chassis = LaunchConfiguration('start_chassis', default='true')
    start_lidar = LaunchConfiguration('start_lidar', default='true')
    can_port = LaunchConfiguration('can_port', default='can0')
    pcd_path = LaunchConfiguration(
        'pcd_path', default=os.path.join(pkg, 'maps', 'ranger_map.pcd'))
    map_yaml = LaunchConfiguration(
        'map', default=os.path.join(pkg, 'maps', 'ranger_map.yaml'))

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('start_chassis', default_value='true', description='Start ranger_base_node'),
        DeclareLaunchArgument('start_lidar', default_value='true', description='Start livox_ros_driver2_node'),
        DeclareLaunchArgument('can_port', default_value='can0', description='SocketCAN port'),
        DeclareLaunchArgument(
            'pcd_path', default_value=os.path.join(pkg, 'maps', 'ranger_map.pcd'),
            description='Target 3D PCD map for ICP localization'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg, 'maps', 'ranger_map.yaml'),
            description='Static 2D map YAML matching the PCD map'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'real_navigation.launch.py')),
            launch_arguments={
                'mode': 'nav',
                'localization': 'icp',
                'use_rviz': use_rviz,
                'start_chassis': start_chassis,
                'start_lidar': start_lidar,
                'can_port': can_port,
                'pcd_path': pcd_path,
                'map': map_yaml,
            }.items(),
        ),
    ])
