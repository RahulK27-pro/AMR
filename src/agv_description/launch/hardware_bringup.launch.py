#!/usr/bin/env python3
"""
AMR Master Hardware Bringup Launch File
=======================================
Brings up the complete physical robot hardware on Raspberry Pi 5:
  1. AMR Hardware Drive Node   : Subscribes to /cmd_vel, drives motors, computes /odom
  2. AMR 6-Axis IMU Node       : Reads GY-91 MPU-6500 on I2C bus 1 (0x68), publishes /imu/data
  3. Robot State Publisher     : Broadcasts chassis & wheel TF frames (r=0.035m, L=0.240m, Dia=70mm)
  4. Robot Localization (EKF)  : Fuses /odom + /imu/data -> /odometry/filtered & broadcasts odom->base_link TF
  5. YDLIDAR X2 Driver         : Connects to /dev/ttyUSB0 (115200 baud) and publishes /scan

Verification Command:
  ros2 topic hz /scan /imu/data /odom /odometry/filtered
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('agv_description')

    urdf_path = os.path.join(pkg_dir, 'urdf', 'warehouse_agv.urdf')
    ekf_config_path = os.path.join(pkg_dir, 'config', 'ekf_hardware.yaml')
    lidar_config_path = os.path.join(pkg_dir, 'config', 'ydlidar_x2.yaml')
    slam_config_path = os.path.join(pkg_dir, 'config', 'mapper_params_hardware.yaml')

    with open(urdf_path, 'r') as f:
        robot_description_content = f.read()

    # Launch Configurations & Arguments
    enable_lidar = LaunchConfiguration('enable_lidar')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_imu = LaunchConfiguration('enable_imu')
    enable_motors = LaunchConfiguration('enable_motors')
    enable_slam = LaunchConfiguration('enable_slam')
    use_ml_feedforward = LaunchConfiguration('use_ml_feedforward')
    ff_model_path = LaunchConfiguration('ff_model_path')
    enable_imu_wz_trim = LaunchConfiguration('enable_imu_wz_trim')
    enable_cross_wheel_coupling = LaunchConfiguration('enable_cross_wheel_coupling')
    enable_saturation_coupling = LaunchConfiguration('enable_saturation_coupling')

    declare_lidar = DeclareLaunchArgument(
        'enable_lidar', default_value='true',
        description='Whether to launch YDLIDAR X2 driver node'
    )
    declare_ekf = DeclareLaunchArgument(
        'enable_ekf', default_value='true',
        description='Whether to launch robot_localization EKF filter'
    )
    declare_imu = DeclareLaunchArgument(
        'enable_imu', default_value='true',
        description='Whether to launch MPU-6500 IMU node'
    )
    declare_motors = DeclareLaunchArgument(
        'enable_motors', default_value='true',
        description='Whether to launch differential drive motor & odometry node'
    )
    declare_slam = DeclareLaunchArgument(
        'enable_slam', default_value='false',
        description='Whether to launch SLAM Toolbox onboard the robot'
    )
    declare_use_ml_ff = DeclareLaunchArgument(
        'use_ml_feedforward', default_value='false',
        description='Whether to enable pure-Python ML residual feedforward in motor drive node'
    )
    declare_ff_model = DeclareLaunchArgument(
        'ff_model_path', default_value='',
        description='Optional explicit path to motor_feedforward.json'
    )
    declare_imu_wz_trim = DeclareLaunchArgument(
        'enable_imu_wz_trim', default_value='true',
        description='Whether to enable 50 Hz /imu/data yaw-rate trim in motor drive node'
    )
    declare_cross_wheel = DeclareLaunchArgument(
        'enable_cross_wheel_coupling', default_value='true',
        description='Whether to enable encoder cross-wheel yaw coupling when IMU is unavailable'
    )
    declare_sat_coupling = DeclareLaunchArgument(
        'enable_saturation_coupling', default_value='true',
        description='Whether to couple L/R wheel saturation to preserve turn rate wz'
    )

    # 1. Robot State Publisher (Static & Kinematic TFs from URDF)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': False
        }]
    )

    # 2. AMR Hardware Drive & Odometry Node
    motor_drive_node = Node(
        package='agv_description',
        executable='amr_hardware_drive_node.py',
        name='amr_hardware_drive_node',
        output='screen',
        condition=IfCondition(enable_motors),
        parameters=[{
            'wheel_radius': 0.035,
            'wheel_separation': 0.240,
            # Dec 7 calibration: hardware odometry under-read by ~1.11x linearly (1.1202x angularly).
            # Adjusted ticks_per_rev = 4713 / 1.11 = 4246 while keeping wheel_radius=0.035 aligned with URDF.
            # Recommend verifying physical displacement with a 2 m tape-measure straight run.
            'ticks_per_rev': 4246,
            'max_wheel_speed': 0.65,
            'min_pwm': 18.0,
            'max_pwm': 100.0,
            'max_pwm_cap': 35.0,
            'min_pivot_pwm': 16.0,
            'max_pivot_pwm': 22.0,
            'ff_offset': 0.0,
            'ff_slope': 110.0,
            'breakaway_pwm': 14.5,
            'pid_kp': 85.0,
            'pid_ki': 160.0,
            'odom_rate': 50.0,
            'cmd_vel_timeout': 1.5,
            'nav_cmd_vel_timeout': 0.45,
            'stall_duty_threshold': 20.0,
            'stall_timeout': 0.6,
            'publish_tf': False,  # EKF publishes odom -> base_link
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'swap_encoders': False,
            'invert_odom_yaw': False,
            'invert_odom_linear': True,
            'use_ml_feedforward': ParameterValue(use_ml_feedforward, value_type=bool),
            'ff_model_path': ParameterValue(ff_model_path, value_type=str),
            'enable_imu_wz_trim': ParameterValue(enable_imu_wz_trim, value_type=bool),
            'enable_cross_wheel_coupling': ParameterValue(enable_cross_wheel_coupling, value_type=bool),
            'enable_saturation_coupling': ParameterValue(enable_saturation_coupling, value_type=bool),
            'imu_wz_kp': 0.35,
            'imu_wz_ki': 0.80,
            'imu_wz_max_trim': 0.18,
            'use_sim_time': False
        }]
    )

    # 3. AMR 6-Axis IMU Node (MPU-6500 / GY-91)
    imu_node = Node(
        package='agv_description',
        executable='amr_imu_node.py',
        name='amr_imu_node',
        output='screen',
        condition=IfCondition(enable_imu),
        parameters=[{
            'i2c_bus': 1,
            'i2c_address': 0x68,
            'frame_id': 'imu_link',
            'rate': 50.0,
            'calibrate_gyro': True,
            'invert_gyro_z': True,
            'gyro_deadband': 0.005,
            'use_sim_time': False
        }]
    )

    # 4. Robot Localization EKF (Fuses /odom + /imu/data -> /odometry/filtered)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=IfCondition(enable_ekf),
        parameters=[ekf_config_path, {'use_sim_time': False}]
    )

    # 5. YDLIDAR X2 Driver Node (publishes /scan on /dev/ttyUSB0 @ 115200 baud)
    ydlidar_node = Node(
        package='agv_description',
        executable='amr_lidar_node.py',
        name='amr_lidar_node',
        output='screen',
        condition=IfCondition(enable_lidar),
        parameters=[{
            'port': '/dev/ttyUSB0',
            'baudrate': 115200,
            'frame_id': 'laser_frame',
            'range_min': 0.15,
            'range_max': 8.0,
            'num_bins': 360,
            'inverted': True,
            'angle_offset': 180.0,
            'use_sim_time': False
        }]
    )

    # 6. SLAM Toolbox (Optional Onboard Mapping Node)
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
        ),
        condition=IfCondition(enable_slam),
        launch_arguments={
            'slam_params_file': slam_config_path,
            'use_sim_time': 'false',
            'autostart': 'true',
            'use_lifecycle_manager': 'false'
        }.items()
    )

    return LaunchDescription([
        declare_lidar,
        declare_ekf,
        declare_imu,
        declare_motors,
        declare_slam,
        declare_use_ml_ff,
        declare_ff_model,
        declare_imu_wz_trim,
        declare_cross_wheel,
        declare_sat_coupling,
        LogInfo(msg="=== Launching AMR Physical Hardware Stack (Pi 5) ==="),
        robot_state_publisher_node,
        motor_drive_node,
        imu_node,
        ekf_node,
        ydlidar_node,
        slam_node
    ])

