import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('ranger_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    ranger_bringup = get_package_share_directory('ranger_bringup')

    sim = LaunchConfiguration('sim')
    port_name = LaunchConfiguration('port_name')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')

    declare_sim = DeclareLaunchArgument(
        'sim', default_value='true',
        description='Use the built-in kinematic/lidar simulator instead of the CAN driver')
    declare_port = DeclareLaunchArgument(
        'port_name', default_value='can0',
        description='CAN interface of the Ranger Mini V3 (used when sim:=false)')
    declare_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(nav_pkg, 'maps', 'ranger_map.yaml'),
        description='Full path to the map yaml file')
    declare_params = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(nav_pkg, 'config', 'nav2_params.yaml'),
        description='Full path to the Nav2 parameters file')
    declare_autostart = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically activate all Nav2 lifecycle nodes')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Start RViz2 with the Nav2 default view')

    with open(os.path.join(nav_pkg, 'urdf', 'ranger_mini_v3.urdf'), 'r') as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
    )

    sim_base = Node(
        package='ranger_nav',
        executable='sim_base_node.py',
        name='ranger_sim_base',
        output='screen',
        condition=IfCondition(sim),
        parameters=[{
            'initial_x': 2.0,
            'initial_y': 2.0,
            'initial_yaw': 0.0,
            'map_yaml': map_yaml,
        }],
    )

    # Real hardware: CAN driver from the official ranger_ros2 repository.
    # publish_odom_tf must be true so Nav2 receives odom -> base_link.
    hardware_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ranger_bringup, 'launch', 'ranger_mini_v3.launch.py')),
        condition=UnlessCondition(sim),
        launch_arguments={
            'port_name': port_name,
            'robot_model': 'ranger_mini_v3',
            'publish_odom_tf': 'true',
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': 'False',
            'use_sim_time': 'false',
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'rviz_launch.py')),
        condition=IfCondition(use_rviz),
    )

    # Give the base, URDF and scan topics time to come up before Nav2 activates.
    delayed_nav2 = TimerAction(period=2.0, actions=[nav2])

    return LaunchDescription([
        declare_sim, declare_port, declare_map, declare_params,
        declare_autostart, declare_rviz,
        robot_state_publisher,
        sim_base,
        hardware_base,
        delayed_nav2,
        rviz,
    ])
