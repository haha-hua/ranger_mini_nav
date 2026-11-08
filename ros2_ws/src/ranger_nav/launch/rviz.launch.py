import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Stage 3 of the split startup: RViz2 with map, robot model, laser,
    costmaps and paths. The toolbar '2D Goal Pose' tool publishes /goal_pose
    which Nav2 uses for point-and-go navigation."""
    pkg = get_package_share_directory('ranger_nav')

    rviz_config = LaunchConfiguration('rviz_config')

    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg, 'rviz', 'ranger_gazebo_nav.rviz'),
        description='RViz configuration file')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_rviz_config,
        rviz,
    ])
