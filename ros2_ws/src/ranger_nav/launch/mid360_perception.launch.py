import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    fastlio_config = LaunchConfiguration(
        'fastlio_config',
        default=os.path.join(pkg, 'config', 'fastlio_mid360.yaml')
    )
    seg_config = LaunchConfiguration(
        'seg_config',
        default=os.path.join(pkg, 'config', 'segmentation.yaml')
    )
    use_patchworkpp = LaunchConfiguration('use_patchworkpp', default='false')
    patchwork_config = LaunchConfiguration(
        'patchwork_config',
        default=os.path.join(pkg, 'config', 'patchworkpp_real.yaml')
    )
    lidar_x = LaunchConfiguration('lidar_x', default='0.21')
    use_imu_filter = LaunchConfiguration('use_imu_filter', default='true')
    lidar_z_offset = LaunchConfiguration('lidar_z_offset', default='0.47')
    range_min = LaunchConfiguration('range_min', default='0.2')
    scan_min_height = LaunchConfiguration('scan_min_height', default='-0.3')
    scan_max_height = LaunchConfiguration('scan_max_height', default='0.5')
    min_height_above_ground = LaunchConfiguration('min_height_above_ground', default='0.20')

    imu_filter_node = Node(
        condition=IfCondition(use_imu_filter),
        package='imu_complementary_filter',
        executable='complementary_filter_node',
        name='complementary_filter_gain_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'do_bias_estimation': True},
            {'do_adaptive_gain': True},
            {'use_mag': False},
            {'gain_acc': 0.01},
            {'gain_mag': 0.01},
        ],
        remappings=[
            ('/imu/data_raw', '/livox/imu'),
            ('/imu/data', '/imu/data'),
        ]
    )

    fastlio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fastlio_mapping',
        output='screen',
        parameters=[
            fastlio_config,
            {'use_sim_time': use_sim_time}
        ]
    )

    ground_seg_node = Node(
        condition=UnlessCondition(use_patchworkpp),
        package='linefit_ground_segmentation_ros',
        executable='ground_segmentation_node',
        name='ground_segmentation',
        output='screen',
        parameters=[
            seg_config,
            {'use_sim_time': use_sim_time}
        ]
    )

    patchwork_filter_node = Node(
        condition=IfCondition(use_patchworkpp),
        package='ranger_nav',
        executable='mid360_patchwork_filter_node',
        name='mid360_patchwork_filter',
        output='screen',
        parameters=[
            patchwork_config,
            {
                'use_sim_time': use_sim_time,
                'lidar_x': ParameterValue(lidar_x, value_type=float),
            }
        ]
    )

    obstacle_cloud_topic = PythonExpression([
        "'/perception/obstacle_cloud' if '", use_patchworkpp, "' == 'true' else '/segmentation/obstacle'"
    ])

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan_node',
        output='screen',
        remappings=[
            ('cloud_in', obstacle_cloud_topic),
            ('scan', '/scan')
        ],
        parameters=[{
            'use_sim_time': use_sim_time,
            'target_frame': 'livox_frame',
            'transform_tolerance': 0.05,
            'min_height': ParameterValue(scan_min_height, value_type=float),
            'max_height': ParameterValue(scan_max_height, value_type=float),
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.00436,  # ~0.25 deg (1440 beams, matches 2.5cm SLAM grid with zero ray gaps up to 5.7m)
            'scan_time': 0.1,
            'range_min': ParameterValue(range_min, value_type=float),
            'range_max': 25.0,
            'use_inf': True,
            'inf_epsilon': 1.0
        }]
    )

    odom_to_lidar_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_lidar_odom_static_tf',
        arguments=['--frame-id', 'odom', '--child-frame-id', 'lidar_odom', '--x', '0', '--y', '0', '--z', lidar_z_offset],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    pointcloud_ground_filter_node = Node(
        package='ranger_nav',
        executable='pointcloud_ground_filter.py',
        name='pointcloud_ground_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/cloud_registered',
            'output_topic': '/cloud_registered_no_ground',
            'sensor_frame': 'livox_frame',
            'min_height_above_ground': ParameterValue(min_height_above_ground, value_type=float),
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use sim time'),
        DeclareLaunchArgument(
            'fastlio_config',
            default_value=os.path.join(pkg, 'config', 'fastlio_mid360.yaml'),
            description='FAST-LIO YAML configuration file'),
        DeclareLaunchArgument(
            'seg_config',
            default_value=os.path.join(pkg, 'config', 'segmentation.yaml'),
            description='Linefit ground segmentation YAML configuration file'),
        DeclareLaunchArgument(
            'use_patchworkpp',
            default_value='false',
            description='Use Patchwork++ + CropBox + Mid-360 confidence + ROR instead of linefit'),
        DeclareLaunchArgument(
            'patchwork_config',
            default_value=os.path.join(pkg, 'config', 'patchworkpp_real.yaml'),
            description='Patchwork++ & 3D filter YAML configuration file'),
        DeclareLaunchArgument(
            'lidar_x',
            default_value='0.21',
            description='LiDAR X mount offset wrt base_link (m)'),
        DeclareLaunchArgument(
            'use_imu_filter',
            default_value='true',
            description='Run imu_complementary_filter (/livox/imu -> /imu/data)'),
        DeclareLaunchArgument(
            'lidar_z_offset',
            default_value='0.47',
            description='Static Z offset (m) from odom to lidar_odom'),
        DeclareLaunchArgument(
            'range_min',
            default_value='0.2',
            description='Minimum laser scan range (m) for pointcloud_to_laserscan'),
        DeclareLaunchArgument(
            'scan_min_height',
            default_value='-0.3',
            description='Minimum Z height wrt livox_frame (m) projected into 2D /scan'),
        DeclareLaunchArgument(
            'scan_max_height',
            default_value='0.5',
            description='Maximum Z height wrt livox_frame (m) projected into 2D /scan'),
        DeclareLaunchArgument(
            'min_height_above_ground',
            default_value='0.20',
            description='Minimum height above ground (m) kept in /cloud_registered_no_ground'),
        odom_to_lidar_odom_tf,
        imu_filter_node,
        fastlio_node,
        ground_seg_node,
        patchwork_filter_node,
        pointcloud_to_laserscan_node,
        pointcloud_ground_filter_node,
    ])
