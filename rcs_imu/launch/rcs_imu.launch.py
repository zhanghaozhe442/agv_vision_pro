"""独立 IMU 启动，可由任务 launch 包含。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = Path(get_package_share_directory('rcs_imu')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('imu_config', default_value=str(config_dir / 'rcs_imu.yaml')),
        DeclareLaunchArgument('imu_algorithm_config',
                              default_value=str(config_dir / 'rcs_imu_algorithm.yaml')),
        DeclareLaunchArgument('enable_algorithm', default_value='true'),
        Node(package='rcs_imu', executable='rcs_imu_node', name='rcs_imu',
             output='screen',
             parameters=[LaunchConfiguration('imu_config')]),
        Node(package='rcs_imu', executable='rcs_imu_algorithm_node',
             name='rcs_location_algorithm', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_algorithm')),
             parameters=[LaunchConfiguration('imu_algorithm_config')]),
    ])
