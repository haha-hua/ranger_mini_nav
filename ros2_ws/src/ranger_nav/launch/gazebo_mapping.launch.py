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

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='false',
        description='Start Gazebo GUI')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Start RViz2 for mapping and exploration')

    mapping_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gazebo_navigation.launch.py')),
        launch_arguments={
            'mode': 'mapping',
            'gui': gui,
            'use_rviz': use_rviz,
        }.items(),
    )

    return LaunchDescription([
        declare_gui,
        declare_rviz,
        mapping_nav,
    ])
