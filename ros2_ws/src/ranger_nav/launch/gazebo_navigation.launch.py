import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')
    gazebo = LaunchConfiguration('gazebo')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    navigation = LaunchConfiguration('navigation')

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='false',
        description='Start the Gazebo GUI (requires a display); false runs gzserver only')
    declare_gazebo = DeclareLaunchArgument(
        'gazebo', default_value='true',
        description='Start the Gazebo process itself. Set false when Gazebo is '
                    'already running (e.g. the GUI was started manually).')
    declare_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Start RViz2 with the Nav2 default view')
    declare_world = DeclareLaunchArgument(
        'world', default_value=os.path.join(pkg, 'worlds', 'ranger_world.sdf'),
        description='Gazebo world file')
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
    declare_navigation = DeclareLaunchArgument(
        'navigation', default_value='true',
        description='Start Nav2; set false to run Gazebo/robot/bridge only')

    urdf_path = os.path.join(pkg, 'urdf', 'ranger_mini_v3_gazebo.urdf')
    sdf_path = os.path.join(pkg, 'urdf', 'ranger_mini_v3_gazebo.sdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    root = os.environ.get('RANGER_ROOT', '/home/haha_hua/small_car')
    gz_home = os.path.join(root, '.gz_home')

    gazebo_server = ExecuteProcess(
        condition=IfCondition(PythonExpression(
            ["'", gazebo, "' == 'true' and '", gui, "' == 'false'"])),
        cmd=['env', 'HOME=' + gz_home, 'LIBGL_ALWAYS_SOFTWARE=1',
             'ign', 'gazebo', '-s', '-r',
             '--headless-rendering', '--render-engine', 'ogre', '-v', '3', world],
        output='screen')

    gazebo_gui = ExecuteProcess(
        condition=IfCondition(PythonExpression(
            ["'", gazebo, "' == 'true' and '", gui, "' == 'true'"])),
        cmd=['env', 'HOME=' + gz_home,
             'ign', 'gazebo', '-r', '--render-engine', 'ogre', '-v', '3', world],
        output='screen')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_ranger_mini_v3',
        output='screen',
        arguments=[
            '-world', 'ranger_world',
            '-name', 'ranger_mini_v3',
            '-file', sdf_path,
            '-x', '2.0', '-y', '2.0', '-z', '0.31', '-Y', '0.0',
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ranger_gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/livox/lidar/pointcloud/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
        remappings=[
            ('/odom', '/odom_raw'),
            ('/livox/lidar/pointcloud/points', '/livox/lidar/pointcloud_raw'),
            ('/livox/imu', '/livox/imu_raw'),
        ],
    )

    odom_relay = Node(
        package='ranger_nav',
        executable='odom_relay.py',
        name='odom_relay',
        output='screen',
        parameters=[{'use_sim_time': True, 'scan_in': '/scan_unused', 'scan_out': '/scan_unused'}],
    )

    mid360_perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'mid360_perception.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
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

    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'cmd_vel_in_topic': '/cmd_vel_nav',
            'cmd_vel_out_topic': '/cmd_vel',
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

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', os.path.join(pkg, 'rviz', 'ranger_gazebo_nav.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        declare_gui, declare_gazebo, declare_rviz, declare_world, declare_map,
        declare_params, declare_autostart, declare_navigation,
        gazebo_server,
        gazebo_gui,
        robot_state_publisher,
        bridge,
        odom_relay,
        TimerAction(period=3.0, actions=[spawn_robot]),
        TimerAction(period=5.0, actions=[mid360_perception]),
        TimerAction(period=10.0, actions=[nav2], condition=IfCondition(navigation)),
        TimerAction(period=12.0, actions=[rviz]),
    ])
