import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('lidar_sector_tools'),
        'config', 'dart_lidar_params.yaml')
    # params_file 可指向仓库里的 config/dart_lidar_params.yaml（--symlink-install 时改完重启即生效），
    # 也可以是任何自定义文件；文件里没写的键用节点内置默认值。
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='dart_lidar_targets 参数文件（yaml）'),
        Node(
            package='lidar_sector_tools',
            executable='dart_lidar_targets',
            name='dart_lidar_targets',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
