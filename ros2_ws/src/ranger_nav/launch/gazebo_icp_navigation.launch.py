import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')

    gui = LaunchConfiguration('gui', default='false')
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    pcd_path = LaunchConfiguration(
        'pcd_path',
        default=os.path.join(pkg, 'maps', 'gazebo_world_map.pcd'))

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='false',
        description='Start Gazebo GUI')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Start RViz2 for 3D navigation')
    declare_pcd = DeclareLaunchArgument(
        'pcd_path',
        default_value=os.path.join(pkg, 'maps', 'ranger_map.pcd'),
        description='Target PCD file for ICP localization')

    icp_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gazebo_navigation.launch.py')),
        launch_arguments={
            'mode': 'nav',
            'localization': 'icp',
            'pcd_path': pcd_path,
            'gui': gui,
            'use_rviz': use_rviz,
        }.items(),
    )

    return LaunchDescription([
        declare_gui,
        declare_rviz,
        declare_pcd,
        icp_nav,
    ])
