import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    """Stage 1 of the split startup: Gazebo server + Ranger Mini V3 model +
    ROS bridges + kinematic driver. No Nav2 and no RViz here - start
    nav2.launch.py and rviz.launch.py afterwards."""
    pkg = get_package_share_directory('ranger_nav')

    gui = LaunchConfiguration('gui')
    world = LaunchConfiguration('world')
    gazebo = LaunchConfiguration('gazebo')
    spawn = LaunchConfiguration('spawn')

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Start the Gazebo GUI window (requires a display); '
                    'gui:=false runs the headless server for CI tests')
    declare_gazebo = DeclareLaunchArgument(
        'gazebo', default_value='true',
        description='Start the Gazebo process itself. Set false when Gazebo is '
                    'already running (e.g. the GUI was started manually) - this '
                    'launch then only spawns the robot, robot_state_publisher '
                    'and the ROS<->GZ bridge.')
    declare_spawn = DeclareLaunchArgument(
        'spawn', default_value='true',
        description='Spawn the robot model. Set false if the robot is already '
                    'in the world (e.g. after restarting only the bridges).')
    declare_world = DeclareLaunchArgument(
        'world', default_value=os.path.join(pkg, 'worlds', 'ranger_world.sdf'),
        description='Gazebo world file')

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

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ranger_gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/livox/lidar/pointcloud/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
        # Fortress uses scoped frame names; odom_relay.py republishes
        # odom/scan/pointcloud/imu with the standard odom/base_link/livox_frame frames.
        remappings=[
            ('/odom', '/odom_raw'),
            ('/scan', '/scan_raw'),
            ('/livox/lidar/pointcloud/points', '/livox/lidar/pointcloud_raw'),
            ('/livox/imu', '/livox/imu_raw'),
        ],
    )

    odom_relay = Node(
        package='ranger_nav',
        executable='odom_relay.py',
        name='odom_relay',
        output='screen',
        parameters=[{'use_sim_time': True}],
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

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_ranger_mini_v3',
        output='screen',
        condition=IfCondition(spawn),
        arguments=[
            '-world', 'ranger_world',
            '-name', 'ranger_mini_v3',
            '-file', sdf_path,
            '-x', '2.0', '-y', '2.0', '-z', '0.31', '-Y', '0.0',
        ],
    )

    return LaunchDescription([
        declare_gui, declare_gazebo, declare_spawn, declare_world,
        gazebo_server,
        gazebo_gui,
        robot_state_publisher,
        bridge,
        odom_relay,
        TimerAction(period=3.0, actions=[spawn_robot]),
    ])
