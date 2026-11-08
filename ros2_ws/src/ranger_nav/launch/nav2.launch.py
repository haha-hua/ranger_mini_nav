import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Stage 2 of the split startup: Nav2 + RViz. Requires stage 1
    (gazebo.launch.py) to be running so /scan, /odom, TF and /clock exist."""
    pkg = get_package_share_directory('ranger_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    rviz = LaunchConfiguration('rviz')

    declare_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg, 'maps', 'ranger_map.yaml'),
        description='Static map matching the Gazebo world')
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg, 'config', 'nav2_params_gazebo.yaml'),
        description='Nav2 parameters for Gazebo (use_sim_time=true)')
    declare_autostart = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically activate all Nav2 lifecycle nodes')
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Start RViz2 with the ranger view (map, robot model, '
                    'laser, costmaps, 2D Goal Pose tool)')

    velocity_gate = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'cmd_vel_in_topic': '/cmd_vel_nav',
            'cmd_vel_out_topic': '/cmd_vel_safe',
            'transform_tolerance': 0.5,
            'source_timeout': 0.5,
            'stop_pub_timeout': 1.0,
            'polygons': ['StopZone'],
            'StopZone.type': 'polygon',
            'StopZone.points': [0.52, 0.29, 0.52, -0.29, -0.40, -0.29, -0.40, 0.29],
            'StopZone.action_type': 'approach',
            'StopZone.time_before_collision': 1.2,
            'StopZone.simulation_time_step': 0.1,
            'StopZone.max_points': 8,
            'StopZone.enabled': True,
            'observation_sources': ['scan'],
            'scan.type': 'scan',
            'scan.topic': '/scan',
            'scan.enabled': True,
        }],
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': 'False',
            'use_sim_time': 'true',
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=['-d', os.path.join(pkg, 'rviz', 'ranger_gazebo_nav.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_map, declare_params, declare_autostart, declare_rviz,
        nav2,
        # Give the lifecycle nodes a moment so RViz opens onto a live stack.
        TimerAction(period=5.0, actions=[rviz_node]),
    ])
