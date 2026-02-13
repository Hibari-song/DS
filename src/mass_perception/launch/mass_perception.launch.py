"""
MASS Perception System Launch File
海上自主水面船舶多源协同感知系统启动文件

Author: Song Zihao
Date: 2025-01
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 声明参数
    declare_grid_width = DeclareLaunchArgument(
        'grid_width', default_value='4000.0',
        description='Grid map width in meters')
    
    declare_grid_height = DeclareLaunchArgument(
        'grid_height', default_value='4000.0',
        description='Grid map height in meters')
    
    declare_grid_resolution = DeclareLaunchArgument(
        'grid_resolution', default_value='5.0',
        description='Grid resolution in meters')
    
    declare_weather = DeclareLaunchArgument(
        'weather_condition', default_value='0',
        description='Weather condition: 0=CLEAR, 1=LIGHT_FOG, 2=DENSE_FOG, 3=RAIN, 4=HEAVY_RAIN, 5=SNOW')
    
    declare_sea_state = DeclareLaunchArgument(
        'sea_state', default_value='2',
        description='Sea state (Douglas Scale): 0-6')
    
    declare_bandwidth = DeclareLaunchArgument(
        'bandwidth_limit', default_value='10000',
        description='Communication bandwidth limit in bytes/second')

    declare_fusion_rate = DeclareLaunchArgument(
        'fusion_update_rate', default_value='10.0',
        description='Sensor fusion update rate (Hz)')

    declare_confirm = DeclareLaunchArgument(
        'confirmation_threshold', default_value='5',
        description='Frames needed to confirm a target')

    declare_loss = DeclareLaunchArgument(
        'loss_threshold', default_value='10',
        description='Frames missed before losing a target')

    declare_max_cells = DeclareLaunchArgument(
        'max_cells', default_value='100',
        description='Maximum cells to transmit')

    declare_max_targets = DeclareLaunchArgument(
        'max_targets', default_value='20',
        description='Maximum targets to transmit')

    declare_value_threshold = DeclareLaunchArgument(
        'value_threshold', default_value='0.3',
        description='Information value threshold')

    declare_comp_rate = DeclareLaunchArgument(
        'compression_update_rate', default_value='2.0',
        description='Compression update rate (Hz)')

    declare_use_incremental = DeclareLaunchArgument(
        'use_incremental', default_value='true',
        description='Use incremental compression (true/false)')

    declare_algorithm_level = DeclareLaunchArgument(
        'algorithm_level', default_value='3',
        description='Algorithm iteration level (1-3)')

    declare_compression_level = DeclareLaunchArgument(
        'compression_level', default_value='3',
        description='Communication iteration level (1-3)')

    declare_prefer_scan = DeclareLaunchArgument(
        'prefer_scan', default_value='true',
        description='Prefer LaserScan over PointCloud (true/false)')

    declare_local_map_enabled = DeclareLaunchArgument(
        'local_map_enabled', default_value='true',
        description='Publish local front risk grid map (true/false)')

    declare_local_map_forward = DeclareLaunchArgument(
        'local_map_forward', default_value='2000.0',
        description='Local map forward range (m)')

    declare_local_map_backward = DeclareLaunchArgument(
        'local_map_backward', default_value='2000.0',
        description='Local map backward range (m)')

    declare_local_map_half_width = DeclareLaunchArgument(
        'local_map_half_width', default_value='2000.0',
        description='Local map half width (m)')

    declare_local_map_resolution = DeclareLaunchArgument(
        'local_map_resolution', default_value='5.0',
        description='Local map resolution (m/cell)')

    declare_local_map_radius = DeclareLaunchArgument(
        'local_map_radius', default_value='2000.0',
        description='Local map visible radius (m), <=0 disables')

    declare_max_lidar_rate = DeclareLaunchArgument(
        'max_lidar_rate', default_value='5.0',
        description='Max LiDAR processing rate (Hz)')

    declare_max_scan_rate = DeclareLaunchArgument(
        'max_scan_rate', default_value='5.0',
        description='Max LaserScan processing rate (Hz)')

    declare_use_temporal_stability = DeclareLaunchArgument(
        'use_temporal_stability', default_value='true',
        description='Use temporal stability weighting (true/false)')

    declare_stability_weight = DeclareLaunchArgument(
        'stability_weight', default_value='0.3',
        description='Temporal stability weight (0-1)')

    declare_unknown_penalty = DeclareLaunchArgument(
        'unknown_penalty', default_value='0.15',
        description='Unknown penalty for unstable cells (0-1)')

    declare_local_map_frame = DeclareLaunchArgument(
        'local_map_frame', default_value='wamv/base_link',
        description='Local map frame id')

    # Multi-source sensor parameters (多源传感器参数)
    declare_lidar_enabled = DeclareLaunchArgument(
        'lidar_enabled', default_value='true',
        description='Enable LiDAR sensor (true/false)')

    declare_radar_enabled = DeclareLaunchArgument(
        'radar_enabled', default_value='true',
        description='Enable Radar sensor (true/false)')

    declare_camera_enabled = DeclareLaunchArgument(
        'camera_enabled', default_value='true',
        description='Enable Camera sensor (true/false)')

    declare_max_radar_rate = DeclareLaunchArgument(
        'max_radar_rate', default_value='10.0',
        description='Max Radar processing rate (Hz)')

    declare_max_camera_rate = DeclareLaunchArgument(
        'max_camera_rate', default_value='5.0',
        description='Max Camera processing rate (Hz)')

    declare_radar_max_range = DeclareLaunchArgument(
        'radar_max_range', default_value='200.0',
        description='Radar max detection range (m)')

    declare_radar_fov = DeclareLaunchArgument(
        'radar_fov', default_value='120.0',
        description='Radar field of view (degrees)')

    declare_camera_max_range = DeclareLaunchArgument(
        'camera_max_range', default_value='300.0',
        description='Camera max effective range (m)')

    declare_camera_fov_h = DeclareLaunchArgument(
        'camera_fov_h', default_value='90.0',
        description='Camera horizontal field of view (degrees)')

    declare_ambient_light = DeclareLaunchArgument(
        'ambient_light', default_value='1.0',
        description='Ambient light factor (0-1, 1=full daylight)')

    declare_sensor_health_timeout = DeclareLaunchArgument(
        'sensor_health_timeout', default_value='3.0',
        description='Sensor data timeout before marked unhealthy (s)')

    declare_use_gps_imu_pose = DeclareLaunchArgument(
        'use_gps_imu_pose', default_value='true',
        description='Use GPS+IMU as primary vehicle pose source (true/false)')

    declare_fusion_conflict_threshold = DeclareLaunchArgument(
        'fusion_conflict_threshold', default_value='0.3',
        description='D-S conflict resolution threshold')

    declare_physics_consistency_enabled = DeclareLaunchArgument(
        'physics_consistency_enabled', default_value='true',
        description='Enable physics-consistency stabilization (true/false)')

    declare_physics_smoothing_base = DeclareLaunchArgument(
        'physics_smoothing_base', default_value='0.28',
        description='Base EMA smoothing factor for fused BPA (0-1)')

    declare_physics_persistence_gain = DeclareLaunchArgument(
        'physics_persistence_gain', default_value='0.55',
        description='Static obstacle persistence gain (0-1)')

    declare_physics_unknown_rise_limit = DeclareLaunchArgument(
        'physics_unknown_rise_limit', default_value='0.08',
        description='Max unknown increase per update (0-1)')

    declare_physics_conflict_unknown_gain = DeclareLaunchArgument(
        'physics_conflict_unknown_gain', default_value='0.35',
        description='Conflict-to-unknown gain (0-1)')

    declare_warning_enter_threshold = DeclareLaunchArgument(
        'warning_enter_threshold', default_value='0.35',
        description='Warning state enter threshold for occupied probability')

    declare_warning_exit_threshold = DeclareLaunchArgument(
        'warning_exit_threshold', default_value='0.25',
        description='Warning state exit threshold for occupied probability')

    declare_danger_enter_threshold = DeclareLaunchArgument(
        'danger_enter_threshold', default_value='0.65',
        description='Danger state enter threshold for occupied probability')

    declare_danger_exit_threshold = DeclareLaunchArgument(
        'danger_exit_threshold', default_value='0.55',
        description='Danger state exit threshold for occupied probability')

    declare_unknown_enter_threshold = DeclareLaunchArgument(
        'unknown_enter_threshold', default_value='0.72',
        description='Unknown state enter threshold')

    declare_unknown_exit_threshold = DeclareLaunchArgument(
        'unknown_exit_threshold', default_value='0.62',
        description='Unknown state exit threshold')

    declare_safe_enter_threshold = DeclareLaunchArgument(
        'safe_enter_threshold', default_value='0.56',
        description='Safe state enter threshold for free probability')

    declare_safe_exit_threshold = DeclareLaunchArgument(
        'safe_exit_threshold', default_value='0.48',
        description='Safe state exit threshold for free probability')
    
    # 共享参数 (origin自动在C++节点中计算为-width/2, -height/2)
    common_params = {
        'grid_width': LaunchConfiguration('grid_width'),
        'grid_height': LaunchConfiguration('grid_height'),
        'grid_resolution': LaunchConfiguration('grid_resolution'),
    }
    
    # 传感器融合节点 (多源: LiDAR + Radar + Camera)
    sensor_fusion_node = Node(
        package='mass_perception',
        executable='sensor_fusion_node',
        name='sensor_fusion',
        output='screen',
        parameters=[
            common_params,
            {
                'update_rate': LaunchConfiguration('fusion_update_rate'),
                'weather_condition': LaunchConfiguration('weather_condition'),
                'sea_state': LaunchConfiguration('sea_state'),
                'ambient_light': LaunchConfiguration('ambient_light'),
                'algorithm_level': LaunchConfiguration('algorithm_level'),
                # Sensor enable flags
                'lidar_enabled': LaunchConfiguration('lidar_enabled'),
                'radar_enabled': LaunchConfiguration('radar_enabled'),
                'camera_enabled': LaunchConfiguration('camera_enabled'),
                # LiDAR params
                'prefer_scan': LaunchConfiguration('prefer_scan'),
                'max_lidar_rate': LaunchConfiguration('max_lidar_rate'),
                'max_scan_rate': LaunchConfiguration('max_scan_rate'),
                # Radar params
                'max_radar_rate': LaunchConfiguration('max_radar_rate'),
                'radar_max_range': LaunchConfiguration('radar_max_range'),
                'radar_fov': LaunchConfiguration('radar_fov'),
                # Camera params
                'max_camera_rate': LaunchConfiguration('max_camera_rate'),
                'camera_max_range': LaunchConfiguration('camera_max_range'),
                'camera_fov_h': LaunchConfiguration('camera_fov_h'),
                # Local map
                'local_map_enabled': LaunchConfiguration('local_map_enabled'),
                'local_map_forward': LaunchConfiguration('local_map_forward'),
                'local_map_backward': LaunchConfiguration('local_map_backward'),
                'local_map_half_width': LaunchConfiguration('local_map_half_width'),
                'local_map_resolution': LaunchConfiguration('local_map_resolution'),
                'local_map_frame': LaunchConfiguration('local_map_frame'),
                'local_map_radius': LaunchConfiguration('local_map_radius'),
                # Temporal stability
                'use_temporal_stability': LaunchConfiguration('use_temporal_stability'),
                'stability_weight': LaunchConfiguration('stability_weight'),
                'unknown_penalty': LaunchConfiguration('unknown_penalty'),
                # Fusion
                'fusion_conflict_threshold': LaunchConfiguration('fusion_conflict_threshold'),
                'sensor_health_timeout': LaunchConfiguration('sensor_health_timeout'),
                'use_gps_imu_pose': LaunchConfiguration('use_gps_imu_pose'),
                # Physics-consistency stabilization
                'physics_consistency_enabled': LaunchConfiguration('physics_consistency_enabled'),
                'physics_smoothing_base': LaunchConfiguration('physics_smoothing_base'),
                'physics_persistence_gain': LaunchConfiguration('physics_persistence_gain'),
                'physics_unknown_rise_limit': LaunchConfiguration('physics_unknown_rise_limit'),
                'physics_conflict_unknown_gain': LaunchConfiguration('physics_conflict_unknown_gain'),
                # Hysteresis thresholds
                'warning_enter_threshold': LaunchConfiguration('warning_enter_threshold'),
                'warning_exit_threshold': LaunchConfiguration('warning_exit_threshold'),
                'danger_enter_threshold': LaunchConfiguration('danger_enter_threshold'),
                'danger_exit_threshold': LaunchConfiguration('danger_exit_threshold'),
                'unknown_enter_threshold': LaunchConfiguration('unknown_enter_threshold'),
                'unknown_exit_threshold': LaunchConfiguration('unknown_exit_threshold'),
                'safe_enter_threshold': LaunchConfiguration('safe_enter_threshold'),
                'safe_exit_threshold': LaunchConfiguration('safe_exit_threshold'),
            }
        ],
        remappings=[
            # LiDAR topics
            ('lidar_points', '/wamv/sensors/lidars/lidar_wamv_sensor/points'),
            ('lidar_scan', '/wamv/sensors/lidars/lidar_wamv_sensor/scan'),
            # Radar topics
            ('radar_points', '/wamv/sensors/radar/points'),
            # Camera detection topics (检测结果投影点)
            ('camera_detections', '/wamv/sensors/cameras/camera_wamv_sensor/detections'),
            # Pose
            ('wamv_pose', '/wamv/pose'),
            ('wamv_gps', '/wamv/sensors/gps/gps/fix'),
            ('wamv_imu', '/wamv/sensors/imu/imu/data'),
        ]
    )
    
    # 目标辨识节点
    target_identification_node = Node(
        package='mass_perception',
        executable='target_identification_node',
        name='target_identification',
        output='screen',
        parameters=[
            {
                'confirmation_threshold': LaunchConfiguration('confirmation_threshold'),
                'loss_threshold': LaunchConfiguration('loss_threshold'),
                'grid_resolution': LaunchConfiguration('grid_resolution'),
                'update_rate': LaunchConfiguration('fusion_update_rate'),
                'algorithm_level': LaunchConfiguration('algorithm_level'),
            }
        ]
    )
    
    # 数据压缩节点
    data_compression_node = Node(
        package='mass_perception',
        executable='data_compression_node',
        name='data_compression',
        output='screen',
        parameters=[
            {
                'max_cells': LaunchConfiguration('max_cells'),
                'max_targets': LaunchConfiguration('max_targets'),
                'value_threshold': LaunchConfiguration('value_threshold'),
                'bandwidth_limit': LaunchConfiguration('bandwidth_limit'),
                'update_rate': LaunchConfiguration('compression_update_rate'),
                'use_incremental': LaunchConfiguration('use_incremental'),
                'compression_level': LaunchConfiguration('compression_level'),
            }
        ]
    )
    
    return LaunchDescription([
        # 参数声明
        declare_grid_width,
        declare_grid_height,
        declare_grid_resolution,
        declare_weather,
        declare_sea_state,
        declare_bandwidth,
        declare_fusion_rate,
        declare_confirm,
        declare_loss,
        declare_max_cells,
        declare_max_targets,
        declare_value_threshold,
        declare_comp_rate,
        declare_use_incremental,
        declare_algorithm_level,
        declare_compression_level,
        declare_prefer_scan,
        declare_local_map_enabled,
        declare_local_map_forward,
        declare_local_map_backward,
        declare_local_map_half_width,
        declare_local_map_resolution,
        declare_local_map_radius,
        declare_local_map_frame,
        declare_max_lidar_rate,
        declare_max_scan_rate,
        declare_use_temporal_stability,
        declare_stability_weight,
        declare_unknown_penalty,
        # Multi-source sensor params
        declare_lidar_enabled,
        declare_radar_enabled,
        declare_camera_enabled,
        declare_max_radar_rate,
        declare_max_camera_rate,
        declare_radar_max_range,
        declare_radar_fov,
        declare_camera_max_range,
        declare_camera_fov_h,
        declare_ambient_light,
        declare_sensor_health_timeout,
        declare_use_gps_imu_pose,
        declare_fusion_conflict_threshold,
        declare_physics_consistency_enabled,
        declare_physics_smoothing_base,
        declare_physics_persistence_gain,
        declare_physics_unknown_rise_limit,
        declare_physics_conflict_unknown_gain,
        declare_warning_enter_threshold,
        declare_warning_exit_threshold,
        declare_danger_enter_threshold,
        declare_danger_exit_threshold,
        declare_unknown_enter_threshold,
        declare_unknown_exit_threshold,
        declare_safe_enter_threshold,
        declare_safe_exit_threshold,
        
        # 节点
        sensor_fusion_node,
        target_identification_node,
        data_compression_node,
    ])
