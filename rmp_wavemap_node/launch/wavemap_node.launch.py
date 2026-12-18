"""Launch the wavemap mapping and obstacle extraction node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('rmp_wavemap_node'), 'config', 'wavemap_node.yaml')

    params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Parameter file for the wavemap node')

    wavemap_node = Node(
        package='rmp_wavemap_node',
        executable='wavemap_node',
        name='wavemap_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
    )

    return LaunchDescription([params_file, wavemap_node])
