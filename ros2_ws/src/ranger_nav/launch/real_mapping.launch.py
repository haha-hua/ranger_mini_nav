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
    navigation = LaunchConfiguration('navigation', default='true')
    record_bag = LaunchConfiguration('record_bag', default='true')
    bag_dir = LaunchConfiguration('bag_dir', default='/home/haha_hua/small_car/bags')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('start_chassis', default_value='true', description='Start ranger_base_node'),
        DeclareLaunchArgument('start_lidar', default_value='true', description='Start livox_ros_driver2_node'),
        DeclareLaunchArgument('can_port', default_value='can0', description='SocketCAN port'),
        DeclareLaunchArgument('navigation', default_value='true', description='Enable Nav2 exploration control'),
        DeclareLaunchArgument('record_bag', default_value='true', description='Auto-record rosbag2 during real_mapping'),
        DeclareLaunchArgument('bag_dir', default_value='/home/haha_hua/small_car/bags', description='Bag output directory'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'real_navigation.launch.py')),
            launch_arguments={
                'mode': 'mapping',
                'use_rviz': use_rviz,
                'start_chassis': start_chassis,
                'start_lidar': start_lidar,
                'can_port': can_port,
                'navigation': navigation,
                'record_bag': record_bag,
                'bag_dir': bag_dir,
            }.items(),
        ),
    ])
