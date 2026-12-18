"""Launch the complete RMP-Nav stack: wavemap mapping/obstacle extraction and the RMP planner."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    planner_share = get_package_share_directory('rmp_planner_ros')
    wavemap_share = get_package_share_directory('rmp_wavemap_node')

    args = [
        DeclareLaunchArgument(
            'planner_params_file',
            default_value=os.path.join(planner_share, 'config', 'rmp_planner_params.yaml'),
            description='Planner parameter file (see config/ and config/environments/)'),
        DeclareLaunchArgument(
            'wavemap_params_file',
            default_value=os.path.join(wavemap_share, 'config', 'wavemap_node.yaml'),
            description='Wavemap node parameter file'),
        DeclareLaunchArgument(
            'publish_static_tf', default_value='true',
            description='Publish the static sensor->vehicle and sensor->camera transforms'),
    ]

    wavemap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(wavemap_share, 'launch', 'wavemap_node.launch.py')),
        launch_arguments={'params_file': LaunchConfiguration('wavemap_params_file')}.items(),
    )

    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(planner_share, 'launch', 'rmp_planner.launch.py')),
        launch_arguments={
            'params_file': LaunchConfiguration('planner_params_file'),
            'publish_static_tf': LaunchConfiguration('publish_static_tf'),
        }.items(),
    )

    return LaunchDescription(args + [wavemap, planner])
