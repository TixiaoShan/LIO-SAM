import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lio_sam')
    params_file = LaunchConfiguration('params_file')

    params_declare = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(share_dir, 'config', 'params.yaml'),
        description='Path to the ROS2 parameters file to use.')

    # The ROS1 branch ships this as launch/include/module_navsat.launch.
    # The GPS factor needs an EKF that fuses IMU and the GPS odometry coming
    # from robot_localization's navsat_transform_node. Both nodes read their
    # parameters from the navsat:/ekf_gps: sections of config/params.yaml.
    return LaunchDescription([
        params_declare,
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_gps',
            parameters=[params_file],
            remappings=[
                ('odometry/filtered', 'odometry/navsat'),
            ],
            output='screen'),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat',
            parameters=[params_file],
            remappings=[
                ('imu', 'imu_correct'),
                ('imu/data', 'imu_correct'),
                ('gps/fix', 'gps/fix'),
                ('odometry/filtered', 'odometry/navsat'),
            ],
            output='screen'),
    ])