import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _make_robot_state_publisher(context):
    pkg = get_package_share_directory('ranger_nav')
    urdf_path = os.path.join(pkg, 'urdf', 'ranger_mini_v3_real.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    lx = LaunchConfiguration('lidar_x').perform(context)
    ly = LaunchConfiguration('lidar_y').perform(context)
    lz = LaunchConfiguration('lidar_z').perform(context)
    lroll = LaunchConfiguration('lidar_roll').perform(context)
    lpitch = LaunchConfiguration('lidar_pitch').perform(context)
    lyaw = LaunchConfiguration('lidar_yaw').perform(context)

    default_origin = '<joint name="lidar_joint" type="fixed">\n    <origin xyz="0.21 0 0.20" rpy="0 0 0"/>'
    custom_origin = f'<joint name="lidar_joint" type="fixed">\n    <origin xyz="{lx} {ly} {lz}" rpy="{lroll} {lpitch} {lyaw}"/>'
    if default_origin in robot_description:
        robot_description = robot_description.replace(default_origin, custom_origin, 1)

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        )
    ]


def _make_bag_recorder(context):
    if LaunchConfiguration('record_bag').perform(context).lower() != 'true':
        return []

    bag_dir = LaunchConfiguration('bag_dir').perform(context)
    os.makedirs(bag_dir, exist_ok=True)
    bag_name = 'real_mapping_' + datetime.now().strftime('%Y%m%d_%H%M%S')
    bag_path = os.path.join(bag_dir, bag_name)

    latest_link = os.path.join(bag_dir, 'latest')
    tmp_link = os.path.join(bag_dir, '.latest_tmp')
    try:
        if os.path.lexists(tmp_link):
            os.unlink(tmp_link)
        os.symlink(bag_name, tmp_link)
        os.replace(tmp_link, latest_link)
    except OSError:
        pass

    topics = [
        '/livox/lidar',
        '/livox/lidar/pointcloud',
        '/livox/imu',
        '/wheel_odom',
        '/odom',
        '/Odometry',
        '/scan',
        '/scan_local',
        '/perception/obstacle_cloud',
        '/perception/obstacle_cloud_local',
        '/tf',
        '/tf_static',
        '/map',
        '/plan',
        '/local_plan',
        '/received_global_plan',
        '/goal_pose',
        '/goal_pose_safe',
        '/cmd_vel_nav',
        '/cmd_vel',
        '/speed_limit',
        '/rosout',
        '/navigate_to_pose/_action/status',
        '/navigate_to_pose/_action/feedback',
    ]

    return [
        ExecuteProcess(
            cmd=[
                'ros2', 'bag', 'record',
                '-o', bag_path,
                '--polling-interval', '500',
                '--max-cache-size', '104857600',
            ] + topics,
            output='screen',
        )
    ]


def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    ranger_bringup = get_package_share_directory('ranger_bringup')

    use_rviz = LaunchConfiguration('use_rviz')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    navigation = LaunchConfiguration('navigation')
    mode = LaunchConfiguration('mode')
    localization = LaunchConfiguration('localization')
    pcd_path = LaunchConfiguration('pcd_path')
    slam_params_file = LaunchConfiguration('slam_params_file')
    start_chassis = LaunchConfiguration('start_chassis')
    start_lidar = LaunchConfiguration('start_lidar')
    can_port = LaunchConfiguration('can_port')
    wheel_odom_topic = LaunchConfiguration('wheel_odom_topic')
    lidar_config = LaunchConfiguration('lidar_config')
    xfer_format = LaunchConfiguration('xfer_format')
    fastlio_config = LaunchConfiguration('fastlio_config')
    seg_config = LaunchConfiguration('seg_config')
    icp_config = LaunchConfiguration('icp_config')
    lidar_z_offset = LaunchConfiguration('lidar_z_offset')
    min_height_above_ground = LaunchConfiguration('min_height_above_ground')
    enable_dynamic_predictor = LaunchConfiguration('enable_dynamic_predictor')

    declarations = [
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg, 'maps', 'ranger_map.yaml'),
            description='Static 2D map YAML for ICP/AMCL nav mode'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg, 'config', 'nav2_params_real.yaml'),
            description='Nav2 parameters for real hardware (use_sim_time=false)'),
        DeclareLaunchArgument('autostart', default_value='true', description='Autostart Nav2 lifecycle nodes'),
        DeclareLaunchArgument('navigation', default_value='true', description='Start Nav2 navigation stack'),
        DeclareLaunchArgument('mode', default_value='nav', description='nav or mapping'),
        DeclareLaunchArgument('localization', default_value='icp', description='icp or amcl (when mode=nav)'),
        DeclareLaunchArgument(
            'pcd_path', default_value=os.path.join(pkg, 'maps', 'ranger_map.pcd'),
            description='Target 3D PCD map for ICP localization'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg, 'config', 'mapper_params_online_async_real.yaml'),
            description='SLAM Toolbox parameters for real hardware'),
        DeclareLaunchArgument('start_chassis', default_value='true', description='Launch ranger_base_node over CAN'),
        DeclareLaunchArgument('start_lidar', default_value='true', description='Launch livox_ros_driver2_node'),
        DeclareLaunchArgument('can_port', default_value='can0', description='SocketCAN interface for Ranger Mini V3'),
        DeclareLaunchArgument(
            'wheel_odom_topic', default_value='/wheel_odom',
            description='Topic for ranger_base wheel odometry (avoids fighting FAST-LIO on /odom)'),
        DeclareLaunchArgument(
            'lidar_config', default_value=os.path.join(pkg, 'config', 'MID360_config.json'),
            description='Livox Mid-360/Mid360s driver JSON config path'),
        DeclareLaunchArgument(
            'xfer_format', default_value='4',
            description='livox_ros_driver2 format: 4=CustomMsg (/livox/lidar) + PointCloud2 (/livox/lidar/pointcloud)'),
        DeclareLaunchArgument(
            'fastlio_config', default_value=os.path.join(pkg, 'config', 'fastlio_mid360_real.yaml'),
            description='FAST-LIO parameters for real Mid-360'),
        DeclareLaunchArgument(
            'seg_config', default_value=os.path.join(pkg, 'config', 'segmentation_real.yaml'),
            description='Linefit ground segmentation parameters for real Mid-360'),
        DeclareLaunchArgument(
            'icp_config', default_value=os.path.join(pkg, 'config', 'icp_localization_real.yaml'),
            description='ICP localization parameters for real Mid-360'),
        DeclareLaunchArgument('lidar_x', default_value='0.21', description='LiDAR mount X offset wrt base_link (m): 0.41m - 0.20m = +0.21m'),
        DeclareLaunchArgument('lidar_y', default_value='0.0', description='LiDAR mount Y offset wrt base_link (m)'),
        DeclareLaunchArgument('lidar_z', default_value='0.20', description='LiDAR mount Z offset wrt base_link (m): 0.51m - 0.31m = 0.20m'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0', description='LiDAR mount roll wrt base_link (rad)'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0', description='LiDAR mount pitch wrt base_link (rad)'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0', description='LiDAR mount yaw wrt base_link (rad)'),
        DeclareLaunchArgument(
            'lidar_z_offset', default_value='0.51',
            description='Static Z offset (m) from odom to lidar_odom (0.31m wheel-ground + 0.20m lidar_z = 0.51m)'),
        DeclareLaunchArgument(
            'min_height_above_ground', default_value='0.20',
            description='Minimum height above ground (m) for 3D RViz cloud'),
        DeclareLaunchArgument(
            'enable_dynamic_predictor', default_value='false',
            description='Legacy 2D /scan predictor (superseded by native C++ ranger_nav::DynamicObstacleLayer in local/global costmaps)'),
        DeclareLaunchArgument(
            'record_bag', default_value='false',
            description='Record key sensor, perception, TF, and Nav2 topics to a rosbag2 archive'),
        DeclareLaunchArgument(
            'bag_dir', default_value='/home/haha_hua/small_car/bags',
            description='Root directory where timestamped rosbag2 archives and bags/latest symlink are stored'),
    ]

    robot_state_publisher_action = OpaqueFunction(function=_make_robot_state_publisher)
    bag_recorder_action = OpaqueFunction(function=_make_bag_recorder)

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    livox_driver = Node(
        condition=IfCondition(start_lidar),
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[
            {'xfer_format': ParameterValue(xfer_format, value_type=int)},
            {'multi_topic': 0},
            {'data_src': 0},
            {'publish_freq': 10.0},
            {'output_data_type': 0},
            {'frame_id': 'livox_frame'},
            {'lvx_file_path': '/tmp/livox_test.lvx'},
            {'user_config_path': lidar_config},
            {'cmdline_input_bd_code': 'livox0000000001'},
        ],
    )

    ranger_chassis = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ranger_bringup, 'launch', 'ranger_mini_v3.launch.py')),
        condition=IfCondition(start_chassis),
        launch_arguments={
            'use_sim_time': 'false',
            'port_name': can_port,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'odom_topic_name': wheel_odom_topic,
            'simulated_robot': 'false',
            'publish_odom_tf': 'false',
            'robot_model': 'ranger_mini_v3',
        }.items(),
    )

    odom_relay = Node(
        package='ranger_nav',
        executable='odom_relay.py',
        name='odom_relay',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'relay_raw_sensors': False,
            'wheel_odom_topic': wheel_odom_topic,
            'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float),
            'lidar_z': ParameterValue(LaunchConfiguration('lidar_z'), value_type=float),
            'lidar_z_offset': ParameterValue(lidar_z_offset, value_type=float),
        }],
    )

    # 通用速度调节器: 依据前向扫掠走廊可用距离 / 障碍物接近速度 / 横向净空连续下发 /speed_limit
    speed_governor = Node(
        package='ranger_nav',
        executable='speed_governor.py',
        name='speed_governor',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float),
            'front_x': 0.37,
            'rear_x': -0.37,
            'half_width': 0.25,
        }],
    )

    # 行人运动预测 (默认关闭, 避免真实杂乱环境中桌腿/门框触发假性预测墙; 移动行人交由 3D STVL 实时处理)
    dynamic_obstacle_predictor = Node(
        condition=IfCondition(enable_dynamic_predictor),
        package='ranger_nav',
        executable='dynamic_obstacle_predictor.py',
        name='dynamic_obstacle_predictor',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'lidar_x': ParameterValue(LaunchConfiguration('lidar_x'), value_type=float),
        }],
    )

    mid360_perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'mid360_perception.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'fastlio_config': fastlio_config,
            'seg_config': seg_config,
            'use_patchworkpp': 'true',
            'patchwork_config': os.path.join(pkg, 'config', 'patchworkpp_real.yaml'),
            'lidar_x': LaunchConfiguration('lidar_x'),
            'use_imu_filter': 'false',
            'lidar_z_offset': lidar_z_offset,
            'range_min': '0.22',
            'scan_min_height': '-0.35',
            'scan_max_height': '0.22',
            'min_height_above_ground': min_height_above_ground,
        }.items(),
    )

    slam_toolbox = Node(
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': False}],
    )

    map_server = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file, {'yaml_filename': map_yaml, 'use_sim_time': False}],
    )

    lifecycle_manager_map_server = Node(
        condition=IfCondition(PythonExpression(
            ["'", mode, "' == 'nav' and '", localization, "' == 'icp'"])),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': autostart,
            'node_names': ['map_server'],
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
            icp_config,
            {'pcd_path': pcd_path, 'use_sim_time': False},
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
            'use_sim_time': False,
        }],
        remappings=[('/cloud_pcd', '/cloud_pcd')],
    )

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
            'use_sim_time': 'false',
        }.items(),
    )

    nav2_navigation_only = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        condition=IfCondition(PythonExpression(
            ["'", navigation, "' == 'true' and ('", mode, "' == 'mapping' or ('", mode, "' == 'nav' and '", localization, "' == 'icp'))"])),
        launch_arguments={
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': 'False',
            'use_sim_time': 'false',
        }.items(),
    )

    goal_safe_projector = Node(
        condition=IfCondition(navigation),
        package='ranger_nav',
        executable='goal_safe_projector.py',
        name='goal_safe_projector',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'cost_threshold': 85,
            'max_search_radius': 3.0,
            'robot_radius': 0.25,
            'check_footprint_orientation': True,
            'footprint_half_length': 0.37,
            'footprint_half_width': 0.25,
            'allow_unknown_goals': True,
        }],
    )

    obstacle_wall_accumulator = Node(
        package='ranger_nav',
        executable='obstacle_wall_accumulator.py',
        name='obstacle_wall_accumulator',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_frame': 'map',
            'mode': mode,
            'map_topic': '/map',
            'wall_topic': '/obstacles_wall_cloud',
            'min_z': 0.05,
            'max_z': 1.80,
            'voxel_step': 0.10,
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
        parameters=[{'use_sim_time': False}],
    )

    actions = list(declarations)
    if not os.environ.get('CYCLONEDDS_URI'):
        cyclone_cfg = os.path.join(pkg, 'config', 'cyclonedds_local.xml')
        if os.path.isfile(cyclone_cfg):
            actions.append(SetEnvironmentVariable('CYCLONEDDS_URI', f'file://{cyclone_cfg}'))

    return LaunchDescription(actions + [
        robot_state_publisher_action,
        joint_state_publisher,
        livox_driver,
        ranger_chassis,
        odom_relay,
        TimerAction(period=2.5, actions=[mid360_perception]),
        TimerAction(period=4.0, actions=[bag_recorder_action]),
        TimerAction(period=5.0, actions=[
            slam_toolbox,
            map_server,
            lifecycle_manager_map_server,
            icp_node,
            pcd_publisher,
        ]),
        TimerAction(period=6.5, actions=[obstacle_wall_accumulator]),
        TimerAction(period=8.0, actions=[
            nav2_amcl,
            nav2_navigation_only,
            goal_safe_projector,
            speed_governor,
            dynamic_obstacle_predictor,
        ]),
        TimerAction(period=9.5, actions=[rviz]),
    ])
