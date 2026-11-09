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
    mode = LaunchConfiguration('mode')
    localization = LaunchConfiguration('localization')
    pcd_path = LaunchConfiguration('pcd_path')
    slam_params_file = LaunchConfiguration('slam_params_file')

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
    declare_mode = DeclareLaunchArgument(
        'mode', default_value='nav',
        description='Operation mode: nav (navigate in known map) or mapping (online slam exploration)')
    declare_localization = DeclareLaunchArgument(
        'localization', default_value='icp',
        description='Localization method in nav mode: icp (3D point cloud matching) or amcl (2D scan matching)')
    declare_pcd = DeclareLaunchArgument(
        'pcd_path', default_value=os.path.join(pkg, 'maps', 'ranger_map.pcd'),
        description='Target 3D PCD pointcloud map file for ICP localization')
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg, 'config', 'mapper_params_online_async.yaml'),
        description='SLAM Toolbox parameters for mapping mode')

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

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}],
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

    # 1. SLAM Toolbox: 在线无图建图与打点探索 (mode == 'mapping')
    slam_toolbox = Node(
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': True}],
    )

    # 2. 3D 点云 ICP 匹配定位与地图发布 (mode == 'nav' and localization == 'icp')
    map_server = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file, {'yaml_filename': map_yaml, 'use_sim_time': True}],
    )

    lifecycle_manager_map_server = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': autostart,
            'node_names': ['map_server']
        }],
    )

    icp_node = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='icp_registration',
        executable='icp_registration_node',
        name='icp_registration',
        output='screen',
        parameters=[
            os.path.join(pkg, 'config', 'icp_localization.yaml'),
            {'pcd_path': pcd_path, 'use_sim_time': True}
        ],
    )

    pcd_publisher = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='pcl_ros',
        executable='pcd_to_pointcloud',
        name='pcd_to_pointcloud',
        output='screen',
        parameters=[{
            'file_name': pcd_path,
            'tf_frame': 'map',
            'interval_time_ms': 2000,
            'use_sim_time': True,
        }],
        remappings=[('/cloud_pcd', '/cloud_pcd')]
    )

    # 3. Nav2 传统 AMCL 导航 (mode == 'nav' and localization == 'amcl')
    nav2_amcl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        condition=IfCondition(PythonExpression(
            ["'", navigation, "' == 'true' and '", mode, "' == 'nav' and '", localization, "' == 'amcl'"])),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': 'False',
            'use_sim_time': 'true',
        }.items(),
    )

    # 4. Nav2 纯导航栈 (用于 mapping 在线建图探索，或 icp 3D 点云匹配导航)
    nav2_navigation_only = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        condition=IfCondition(PythonExpression(
            ["'", navigation, "' == 'true' and ('", mode, "' == 'mapping' or ('", mode, "' == 'nav' and '", localization, "' == 'icp'))"])),
        launch_arguments={
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': 'False',
            'use_sim_time': 'true',
        }.items(),
    )

    goal_safe_projector = Node(
        condition=IfCondition(navigation),
        package='ranger_nav',
        executable='goal_safe_projector.py',
        name='goal_safe_projector',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'cost_threshold': 85,
            'max_search_radius': 3.0,
            'robot_radius': 0.35,
        }],
    )

    obstacle_wall_accumulator = Node(
        package='ranger_nav',
        executable='obstacle_wall_accumulator.py',
        name='obstacle_wall_accumulator',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'map_frame': 'map',
            'mode': mode,
            'obstacle_topic': '/segmentation/obstacle',
            'wall_topic': '/obstacles_wall_cloud',
            'voxel_size': 0.10,
            'min_z': 0.10,
            'max_z': 1.80,
            'pcd_init_path': PythonExpression(["'' if '", mode, "' == 'mapping' else '", pcd_path, "'"]),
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
        declare_mode, declare_localization, declare_pcd, declare_slam_params,
        gazebo_server,
        gazebo_gui,
        robot_state_publisher,
        joint_state_publisher,
        bridge,
        odom_relay,
        TimerAction(period=3.0, actions=[spawn_robot]),
        TimerAction(period=5.0, actions=[mid360_perception]),
        # 在线建图或 ICP 定位模块在感知就绪后启动 (8.0s)
        TimerAction(period=8.0, actions=[
            slam_toolbox,
            map_server,
            lifecycle_manager_map_server,
            icp_node,
            pcd_publisher,
        ]),
        TimerAction(period=9.5, actions=[
            obstacle_wall_accumulator,
        ]),
        # Nav2 导航模块与目标安全守护在定位/建图就绪后启动 (11.0s)
        TimerAction(period=11.0, actions=[
            nav2_amcl,
            nav2_navigation_only,
            goal_safe_projector,
        ]),
        TimerAction(period=13.0, actions=[rviz]),
    ])
