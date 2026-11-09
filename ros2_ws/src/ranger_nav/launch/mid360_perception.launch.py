import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg = get_package_share_directory('ranger_nav')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    scan_range_max = LaunchConfiguration('scan_range_max', default='15.0')

    fastlio_config = os.path.join(pkg, 'config', 'fastlio_mid360.yaml')
    seg_config = os.path.join(pkg, 'config', 'segmentation.yaml')

    imu_filter_node = Node(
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
        package='linefit_ground_segmentation_ros',
        executable='ground_segmentation_node',
        name='ground_segmentation',
        output='screen',
        parameters=[
            seg_config,
            {'use_sim_time': use_sim_time}
        ]
    )

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan_node',
        output='screen',
        remappings=[
            ('cloud_in', '/segmentation/obstacle'),
            ('scan', '/scan')
        ],
        parameters=[{
            'use_sim_time': use_sim_time,
            'target_frame': 'livox_frame',
            'transform_tolerance': 0.05,
            'min_height': -0.3,
            'max_height': 0.5,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087,  # ~0.5 deg
            'scan_time': 0.1,
            'range_min': 0.48,
            'range_max': scan_range_max,
            'use_inf': True,
            'inf_epsilon': 1.0
        }]
    )

    odom_to_lidar_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_lidar_odom_static_tf',
        arguments=['--frame-id', 'odom', '--child-frame-id', 'lidar_odom', '--x', '0', '--y', '0', '--z', '0.47'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use sim time'),
        odom_to_lidar_odom_tf,
        imu_filter_node,
        fastlio_node,
        ground_seg_node,
        pointcloud_to_laserscan_node,
    ])
